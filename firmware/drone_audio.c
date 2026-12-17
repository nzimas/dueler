/* SPDX-License-Identifier: GPL-3.0-only
 * Dueler, a firmware for the M-VAVE SMC-Mixer. Copyright (c) 2026 Nuno Zimas. */
#include "smcpad_usb_cfg.h"
#include "smcpad_rt.h"
#include "drone_audio.h"
#include "drone_synth.h"
#include "smcmixer_hw.h"

#if SMC_MIXER && (SMCPAD_BT_AUDIO || SMCPAD_USB_AUDIO)
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { BLOCK_US = 1000, BLOCK_FRAMES = DRONE_SAMPLE_RATE / 1000, TONE_MS = 2000, TONE_PERIOD = 60 };
static uint32_t tone_end;
static unsigned tone_phase;
static uint16_t faders[DRONE_STRIPS];
static bool synth_enabled, console_faders;
/* Between Pause and the end of the release tail: faders still play, Play is dim. */
static bool stopping;
static uint32_t rendered_blocks, peak_render_us, render_total_us, late_blocks;

/* The panel. Per strip, the top button makes the knob a pan control and the one below it a
 * modulation-depth control; the chosen one is bright, the other dim. Shift + the second button
 * draws new modulation targets for that strip. Play starts the engine (Play lit) and, pressed
 * again, lets it die away (Play dim through the tail, then dark). Pause is the gesture recorder.
 * Shift + knobs 1 to 4 set the master plate: mix, decay, damping, motion; Shift + knob 7 the DJ
 * filter, Shift + knob 8 the volume (and drive). Right, the rightmost button of the bottom row,
 * draws new drones and flashes; Shift + Right switches between the drone path and the mixed
 * path (drones on strips 1-4, circuits on 5-8).
 *
 * On the circuit strips (5-8 of the mixed path) the two lower strip buttons work too. The third
 * links the strip's charge with the strip to its right (tap to toggle; held, the knob sets how
 * long a discharge lasts). The bottom one holds the strip's gate open, so it bursts on its own. */
enum { KNOB_PAN, KNOB_MOD };
enum { PATCH_FLASH_MS = 150 };
/* Right: a tap cuts to new drones. Held for 0.4 s, in the drone path it morphs into a new patch
 * over 8 s (Right blinks
 * meanwhile). Shift + Right switches path on the press. */
enum { MORPH_HOLD_MS = 400, MORPH_MS = 8000 };
static bool right_down, right_done;
static uint32_t right_down_at;

/* Bluetooth switches on or off only after its button is held for a second, so a stray tap in
 * the middle of a performance cannot cut the speaker off. Shift or Play pressed meanwhile
 * cancels it: Shift + Bluetooth + Play is the bootloader combination. */
enum { BLUETOOTH_HOLD_MS = 1000 };
static bool bluetooth_down;
static uint32_t bluetooth_down_at;
/* Turning a pan knob shows the pan on the eight bottom-row buttons from Record to Left for this
 * long after the last turn. */
enum { PAN_METER_MS = 1500, PAN_METER_FIRST = SMCMIXER_BTN_RECORD, PAN_METER_LEDS = 8 };
static uint32_t pan_meter_at;
static int pan_meter_strip = -1;
/* The same meter shows a strip's modulation depth while its knob sets depth: centre 0, Record
 * -127 (inverted), Left +127. */
static bool pan_meter_depth;
/* Shift + knobs 1 to 4 set the plate, shown as a bar on the same eight buttons: Record alone lit
 * at 0, all eight at 100, the last one dim when it is half way. The settings are kept in key 32,
 * written 5 s after the last turn (flash wear). */
enum { STORE_KEY_REVERB = 32, REVERB_SAVE_MS = 5000, REVERB_STEP = 2, REVERB_MAGIC = 0x7a };
/* The master volume is kept like the plate (the filter starts at the centre every time). */
enum { STORE_KEY_VOLUME = 33, VOLUME_MAGIC = 0x7c, VOLUME_STEP = 1, FILTER_STEP = 2 };
/* verb_meter beyond the plate's four: */
enum { METER_VOLUME = DRONE_VERB_PARAMS, METER_FILTER };
static int verb_meter = -1;
static bool reverb_dirty;
static uint32_t reverb_changed_at;
/* Sessions live on the same eight buttons, with Shift: Shift + hold one for 0.6 s stores, Shift +
 * tap recalls. Each path has its own eight (drone sessions in keys 16..23, mixed in 24..31; the old rhythm
 * path's sessions there no longer load and show empty).
 * While Shift is held the buttons show the path's sessions: empty slots dark, stored ones dim,
 * the one last stored or recalled bright; a store flashes it. A new patch or path ends "active".
 *
 * Without Shift, in the drone path, the seven buttons from Rewind to Left are a keyboard in the
 * patch's scale: each plays the patch from that degree of the scale (Rewind the root). The key
 * playing is bright, the others dim. While the pan meter shows, it has the buttons to itself. */
enum { SESSION_SLOTS = 8, SESSION_HOLD_MS = 600, SESSION_FLASH_MS = 400, STORE_KEY_SESSION = 16 };
enum { KEYBOARD_FIRST = SMCMIXER_BTN_REWIND, KEYBOARD_KEYS = 7 };
static bool session_stored[2][SESSION_SLOTS];
static int session_active = -1, session_down = -1, session_flash = -1;
static bool session_saved_on_press;
static uint32_t session_down_at, session_flash_at;
static uint8_t session_buffer[DRONE_SESSION_BYTES] __attribute__((aligned(4)));
static bool session_store(int slot);
static bool session_recall(int slot);
/* The gesture recorder, on Pause. Empty (dark): a tap starts recording what the
 * panel does (bright): faders, pans, depths, gates, links, holds and keys, as the values
 * they arrive at. A second tap closes the loop and plays it at once, over and over (Pause
 * blinks); a tap stops it (dim), another plays it again from the start. Holding Pause 0.6 s
 * empties it (a fast blink, then dark). While it plays, a fader moved by hand takes its strip
 * back until the loop is stopped; at the stop every replayed fader returns to where its fader
 * stands. It holds 1536 moves or about four minutes, whichever comes first. */
enum { REC_EMPTY, REC_RECORDING, REC_PLAYING, REC_STOPPED };
enum { GESTURE_EVENTS = 1536, GESTURE_TICK_MS = 4, GESTURE_CLEAR_MS = 600, GESTURE_CLEARED_FLASH_MS = 500 };
/* G_MASTER: strip 0 is the volume, strips 1..4 the plate's four settings, 5 the filter. */
enum { MASTER_VOLUME = 0, MASTER_FILTER = 5 };
enum { G_FADER, G_PAN, G_DEPTH, G_GATE, G_LINK, G_HOLD, G_KEY, G_MASTER };
typedef struct {
    uint16_t tick;          /* 4 ms steps from the start of the loop */
    uint8_t what;           /* kind << 3 | strip */
    uint8_t value;          /* fader / 4, pan + 64, depth + 127, gate - 1, link, hold, key, volume %, reverb % or filter + 100 */
} Gesture;
static Gesture gestures[GESTURE_EVENTS];
static unsigned gesture_count, gesture_next;
static uint8_t recorder = REC_EMPTY;
static uint32_t gesture_start, gesture_ticks, play_start, cleared_at;
static bool record_down, record_done, cleared_flash;
static uint32_t record_down_at;
/* Faders: recorded at most every 8 ms a strip, the latest position kept until then. */
static int16_t fader_pending[DRONE_STRIPS], fader_recorded[DRONE_STRIPS];
static uint16_t fader_recorded_tick[DRONE_STRIPS];
static uint8_t faders_replayed, faders_taken;
static void gesture(unsigned kind, unsigned strip, int value);
static void flash_patch(void);
static uint32_t gesture_tick(uint32_t since);
static uint8_t knob_mode[DRONE_STRIPS];
static uint32_t patch_flash_at;
static bool patch_flash;
static uint32_t seed_count;
static bool link_down[DRONE_STRIPS], link_turned[DRONE_STRIPS];
#if SMCPAD_BT_AUDIO
enum { BT_MAX_BACKLOG_US = 16000, BT_HIGH_WATER = 18 };
static uint32_t bt_last_block;
static bool bt_clock_running;
#endif

static uint32_t fresh_seed(void)
{
    return smcpad_micros() ^ (++seed_count * 0x9e3779b9u) ^ 0x5bd1e995u;
}

static void reply(const char *message)
{
    smcpad_serial_write((const uint8_t *)message, strlen(message));
    smcpad_serial_flush();
}

static int hex_digit(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

#if SMCPAD_BT_AUDIO
static bool parse_address(const char *text, uint8_t address[6])
{
    if (strlen(text) != 12) return false;
    for (unsigned i = 0; i < 6; ++i) {
        const int hi = hex_digit(text[2 * i]);
        const int lo = hex_digit(text[2 * i + 1]);
        if (hi < 0 || lo < 0) return false;
        address[i] = (uint8_t)((hi << 4) | lo);
    }
    return true;
}
#endif

void drone_audio_fader(unsigned strip, uint16_t position)
{
    if (strip >= DRONE_STRIPS) return;
    faders[strip] = position;
    if (recorder == REC_PLAYING) faders_taken |= (uint8_t)(1u << strip);
    if (recorder == REC_RECORDING) fader_pending[strip] = (int16_t)(position >> 2);
    if (synth_enabled && !console_faders) drone_synth_fader(strip, position);
}

void drone_audio_play(bool enabled)
{
    drone_synth_release(0);
    stopping = false;
    synth_enabled = enabled;
    console_faders = false;
    for (unsigned i = 0; i < DRONE_STRIPS; ++i)
        drone_synth_fader(i, enabled ? faders[i] : 0);
}

/* Pause: the sound dies away; the engine stops once it is silent (drone_audio_poll). */
static void drone_audio_pause(void)
{
    if (!synth_enabled || stopping) return;
    stopping = true;
    drone_synth_release(1);
}

static void finish_pause(void)
{
    if (!stopping || !drone_synth_released()) return;
    stopping = false;
    synth_enabled = false;
    console_faders = false;
    /* The output stays muted until Play, so the faders' glide to zero is never heard. */
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) drone_synth_fader(i, 0);
}

static bool audition(const char *text)
{
    if (strlen(text) != DRONE_STRIPS) return false;
    uint16_t positions[DRONE_STRIPS];
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        const int digit = hex_digit(text[i]);
        if (digit < 0) return false;
        positions[i] = (uint16_t)digit * 1023u / 15u;
    }
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) drone_synth_fader(i, positions[i]);
    console_faders = true;
    synth_enabled = true;
    return true;
}

static void command(char *line)
{
    if (!strcmp(line, "test")) {
        tone_end = smcpad_millis() + TONE_MS;
        reply("Test tone enabled for two seconds\r\n");
    } else if (!strcmp(line, "stop")) {
        tone_end = smcpad_millis();
        drone_audio_play(false);
        reply("Audio off\r\n");
    } else if (!strncmp(line, "faders ", 7)) {
        reply(audition(line + 7) ? "Audition faders set\r\n" : "Usage: faders followed by eight hex digits\r\n");
    } else if (!strcmp(line, "pause")) {
        drone_audio_pause();
        reply("Releasing\r\n");
    } else if (!strcmp(line, "live")) {
        drone_audio_play(true);
        reply("Physical faders active\r\n");
    } else if (!strncmp(line, "save ", 5) || !strncmp(line, "load ", 5)) {
        const int slot = atoi(line + 5) - 1;
        if (slot < 0 || slot >= SESSION_SLOTS) reply("Usage: save|load SLOT(1-8)\r\n");
        else if (line[0] == 's') reply(session_store(slot) ? "Stored\r\n" : "Not stored\r\n");
        else reply(session_stored[drone_synth_path()][slot] && session_recall(slot) ? "Recalled\r\n" : "Empty slot\r\n");
    } else if (!strncmp(line, "volume", 6) || !strncmp(line, "filter", 6)) {
        const bool volume = line[0] == 'v';
        if (line[6] == ' ') {
            const int value = atoi(line + 7);
            if (volume) {
                drone_synth_set_volume(value);
                reverb_dirty = true;
                reverb_changed_at = smcpad_millis();
            } else {
                drone_synth_set_filter(value);
            }
        }
        char result[48];
        snprintf(result, sizeof(result), volume ? "Volume %d%%\r\n" : "Filter %d\r\n",
                 volume ? drone_synth_volume() : drone_synth_filter());
        reply(result);
    } else if (!strncmp(line, "reverb", 6)) {
        if (line[6] == ' ') {
            char *rest = line + 7;
            for (unsigned i = 0; i < DRONE_VERB_PARAMS && *rest; ++i) drone_synth_set_reverb(i, (int)strtol(rest, &rest, 10));
            reverb_dirty = true;
            reverb_changed_at = smcpad_millis();
        }
        char result[80];
        snprintf(result, sizeof(result), "Reverb mix %d%% decay %d%% damp %d%% motion %d%%\r\n",
                 drone_synth_reverb(DRONE_VERB_MIX), drone_synth_reverb(DRONE_VERB_DECAY),
                 drone_synth_reverb(DRONE_VERB_DAMP), drone_synth_reverb(DRONE_VERB_MOTION));
        reply(result);
    } else if (!strcmp(line, "rec")) {
        static const char *const states[] = {"empty", "recording", "playing", "stopped"};
        char result[80];
        snprintf(result, sizeof(result), "Recorder %s, %u moves, loop %u ms\r\n", states[recorder],
                 gesture_count, (unsigned)(recorder == REC_RECORDING ? gesture_tick(gesture_start) : gesture_ticks) * GESTURE_TICK_MS);
        reply(result);
    } else if (!strncmp(line, "key ", 4)) {
        const int key = atoi(line + 4) - 1;
        if (key < 0 || key >= KEYBOARD_KEYS) {
            reply("Usage: key 1-7\r\n");
        } else if (drone_synth_key() < 0) {
            reply("Keys are for the drone path\r\n");
        } else {
            drone_synth_set_key((unsigned)key);
            char result[64];
            drone_synth_describe_key(result, sizeof(result));
            reply(result);
            reply("\r\n");
        }
    } else if (!strncmp(line, "morph", 5)) {
        const int seconds = line[5] == ' ' ? atoi(line + 6) : 8;
        const unsigned recipe = drone_synth_morph(fresh_seed(), (unsigned)(seconds > 0 && seconds <= 120 ? seconds : 8) * 1000u);
        session_active = -1;
        char result[48];
        snprintf(result, sizeof(result), "Morphing to %s\r\n", drone_synth_recipe_name(recipe));
        reply(result);
    } else if (!strcmp(line, "new")) {
        session_active = -1;
        const unsigned recipe = drone_synth_new_patch(fresh_seed());
        char result[48];
        snprintf(result, sizeof(result), "New patch: %s\r\n", drone_synth_recipe_name(recipe));
        reply(result);
    } else if (!strncmp(line, "recipe ", 7)) {
        session_active = -1;
        const unsigned recipe = drone_synth_new_patch_from((unsigned)atoi(line + 7), fresh_seed());
        char result[48];
        snprintf(result, sizeof(result), "New patch: %s\r\n", drone_synth_recipe_name(recipe));
        reply(result);
    } else if (!strcmp(line, "circuit") || !strncmp(line, "circuit ", 8)) {
        session_active = -1;
        const unsigned recipe = drone_synth_new_circuit(line[7] ? (uint32_t)strtoul(line + 8, NULL, 10) : fresh_seed());
        char result[48];
        snprintf(result, sizeof(result), "Circuits: %s\r\n", drone_synth_recipe_name(recipe));
        reply(result);
    } else if (!strcmp(line, "drone") || !strcmp(line, "mixed")) {
        const unsigned want = line[0] == 'm' ? DRONE_PATH_MIXED : DRONE_PATH_DRONE;
        if (drone_synth_path() != want) {
            drone_synth_switch_path(fresh_seed());
            session_active = -1;
        }
        char result[48];
        snprintf(result, sizeof(result), "Path %s, patch %s\r\n", line,
                 drone_synth_recipe_name(drone_synth_recipe()));
        reply(result);
    } else if (!strcmp(line, "mods")) {
        char result[128], targets[96];
        const bool mixed = drone_synth_path() == DRONE_PATH_MIXED;
        snprintf(result, sizeof(result), "Patch %s (%s)", drone_synth_recipe_name(drone_synth_recipe()),
                 mixed ? "mixed" : "drone");
        reply(result);
        if (mixed) {
            snprintf(result, sizeof(result), " circuits %s", drone_synth_recipe_name(drone_synth_circuit()));
            reply(result);
        }
        drone_synth_describe_key(targets, sizeof(targets));
        reply(" ");
        reply(targets);
        reply("\r\n");
        for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
            drone_synth_describe_mod(i, targets, sizeof(targets));
            snprintf(result, sizeof(result), "Strip %u knob=%s pan=%d depth=%d targets=%s", i + 1,
                     knob_mode[i] == KNOB_PAN ? "pan" : "mod", drone_synth_pan(i),
                     drone_synth_mod_depth(i), targets);
            reply(result);
            if (mixed && i >= DRONE_STRIPS / 2) {
                snprintf(result, sizeof(result), " gate=%dms hold=%d link=%d starts=%u",
                         drone_synth_gate(i), drone_synth_held(i),
                         drone_synth_link(i), (unsigned)drone_synth_starts(i));
                reply(result);
                drone_synth_describe_circuit(i, targets, sizeof(targets));
                reply(" ");
                reply(targets);
            }
            reply("\r\n");
        }
    } else if (!strncmp(line, "pan ", 4) || !strncmp(line, "mod ", 4) || !strncmp(line, "link ", 5) ||
               !strncmp(line, "hold ", 5) || !strncmp(line, "gate ", 5)) {
        /* pan|mod|link|hold|gate STRIP VALUE; strips 1..8 */
        char *rest;
        const long strip = strtol(strchr(line, ' ') + 1, &rest, 10);
        const long value = strtol(rest, NULL, 10);
        if (strip < 1 || strip > DRONE_STRIPS) {
            reply("Usage: pan|mod|link|hold|gate STRIP(1-8) VALUE\r\n");
        } else {
            const unsigned i = (unsigned)strip - 1;
            if (!strncmp(line, "pan", 3)) drone_synth_set_pan(i, (int)value);
            else if (!strncmp(line, "mod", 3)) drone_synth_set_mod_depth(i, (int)value);
            else if (!strncmp(line, "link", 4)) drone_synth_set_link(i, (int)value);
            else if (!strncmp(line, "hold", 4)) drone_synth_set_held(i, (int)value);
            else drone_synth_set_gate(i, (int)value);
            reply("Set\r\n");
        }
    } else if (!strcmp(line, "bench")) {
        char result[96];
        const uint32_t average = rendered_blocks ? render_total_us / rendered_blocks : 0;
        snprintf(result, sizeof(result), "Render blocks=%u mean_us=%u peak_us=%u over_budget=%u\r\n",
                 (unsigned)rendered_blocks, (unsigned)average, (unsigned)peak_render_us, (unsigned)late_blocks);
        reply(result);
        rendered_blocks = peak_render_us = render_total_us = late_blocks = 0;
#if SMCPAD_BT_AUDIO
    } else if (!strcmp(line, "bt on") || !strcmp(line, "bt off")) {
        smcpad_a2dp_enable(line[4] == 'n');
        reply(line[4] == 'n' ? "Bluetooth on: looking for a speaker\r\n" : "Bluetooth off\r\n");
    } else if (!strcmp(line, "bt list")) {
        uint8_t a[6];
        int rssi;
        unsigned n = 0;
        char result[48];
        for (; smcpad_a2dp_candidate(n, a, &rssi); ++n) {
            snprintf(result, sizeof(result), "Speaker %02X%02X%02X%02X%02X%02X rssi=%d\r\n",
                     a[0], a[1], a[2], a[3], a[4], a[5], rssi);
            reply(result);
        }
        if (!n) reply("No speakers heard\r\n");
    } else if (!strncmp(line, "pair ", 5)) {
        uint8_t address[6];
        if (!parse_address(line + 5, address)) {
            reply("Usage: pair followed by 12 hex digits\r\n");
        } else {
            reply(smcpad_a2dp_connect(address) ? "Pairing requested\r\n" : "Bluetooth unavailable or already streaming\r\n");
        }
    } else if (!strcmp(line, "status")) {
        uint32_t v[22];
        char result[160];
        smcpad_a2dp_stats(v);
        snprintf(result, sizeof(result),
                 "Bluetooth ready=%u rate=%u encoded=%u sent=%u underruns=%u overruns=%u\r\n",
                 (unsigned)v[0], (unsigned)v[3], (unsigned)v[4], (unsigned)v[5],
                 (unsigned)v[16], (unsigned)v[17]);
        reply(result);
        snprintf(result, sizeof(result),
                 "Bluetooth %s status=%02x:%u hci=%02x:%u channel=%u link=%u replies=%u speakers=%u found=%u saved=%u attempts=%u\r\n",
                 v[12] & 2u ? "on" : "off", (unsigned)v[1], (unsigned)v[6], (unsigned)v[2], (unsigned)v[7],
                 (unsigned)v[8], (unsigned)v[9], (unsigned)v[10], (unsigned)(v[12] >> 2), (unsigned)v[11], (unsigned)(v[12] & 1u),
                 (unsigned)v[13]);
        reply(result);
        snprintf(result, sizeof(result),
                 "Bluetooth queue=%u peak=%u frame_bytes=%u packet_bytes=%u frames_per_packet=%u\r\n",
                 (unsigned)smcpad_a2dp_queued(), (unsigned)v[20], (unsigned)v[21],
                 (unsigned)v[18], (unsigned)v[19]);
        reply(result);
#endif
    } else if (!strcmp(line, "reboot")) {
        smcpad_reset();
    } else if (!strcmp(line, "dfu")) {
        smcpad_enter_bootloader();
    } else if (*line) {
#if SMCPAD_BT_AUDIO
        reply("Dueler build 15 stereo | faders HEX | live | pause | stop | new | morph [S] | recipe N | drone | mixed | circuit [S] | key N | reverb [MIX DECAY DAMP MOTION] | volume [N] | filter [N] | rec | save|load N | mods | pan|mod|link|hold|gate S V | bench | test | bt on|off|list | pair HEXADDRESS | status | reboot | dfu\r\n");
#else
        reply("Dueler build 15 USB | faders HEX | live | pause | stop | new | morph [S] | recipe N | drone | mixed | circuit [S] | key N | reverb [MIX DECAY DAMP MOTION] | volume [N] | filter [N] | rec | save|load N | mods | pan|mod|link|hold|gate S V | bench | test | reboot | dfu\r\n");
#endif
    }
}

static void poll_console(void)
{
    static char line[32];
    static unsigned used;
    static bool overflow;
    if (!smcpad_serial_connected()) {
        used = 0;
        overflow = false;
        return;
    }
    for (unsigned i = 0; i < 16 && smcpad_serial_available(); ++i) {
        const int c = smcpad_serial_read();
        if (c == '\n' || c == '\r') {
            if (!overflow && used) {
                line[used] = '\0';
                command(line);
            }
            used = 0;
            overflow = false;
        } else if (c >= 32 && c <= 126 && used + 1 < sizeof(line)) {
            line[used++] = (char)c;
        } else {
            overflow = true;
        }
    }
}

static void fill_block(int16_t *pcm, unsigned *phase)
{
    const int32_t remaining = (int32_t)(tone_end - smcpad_millis());
    if (remaining <= 0 || remaining > TONE_MS) {
        memset(pcm, 0, BLOCK_FRAMES * 2 * sizeof(*pcm));
        *phase = 0;
        return;
    }
    unsigned gain = remaining < 20 ? (unsigned)remaining : 20;
    const unsigned elapsed = TONE_MS - (unsigned)remaining;
    if (elapsed < gain) gain = elapsed;
    for (unsigned i = 0; i < BLOCK_FRAMES; ++i) {
        const int triangle = *phase < TONE_PERIOD / 2 ? (int)*phase : TONE_PERIOD - (int)*phase;
        const int16_t sample = (int16_t)((triangle - 15) * (int)gain * 4);
        pcm[2 * i] = pcm[2 * i + 1] = sample;
        if (++*phase == TONE_PERIOD) *phase = 0;
    }
}

static int session_slot(unsigned button)
{
    return button >= PAN_METER_FIRST && button < PAN_METER_FIRST + SESSION_SLOTS ? (int)(button - PAN_METER_FIRST) : -1;
}

static int session_key(unsigned path, int slot)
{
    return STORE_KEY_SESSION + (int)path * SESSION_SLOTS + slot;
}

static bool session_store(int slot)
{
    const unsigned path = drone_synth_path();
    const unsigned length = drone_synth_save(session_buffer, sizeof(session_buffer));
    if (!length || smcpad_store_write(session_key(path, slot), session_buffer, (int)length) != (int)length)
        return false;
    session_stored[path][slot] = true;
    session_active = slot;
    session_flash = slot;
    session_flash_at = smcpad_millis();
    return true;
}

static bool session_recall(int slot)
{
    const int length = smcpad_store_read(session_key(drone_synth_path(), slot), session_buffer, sizeof(session_buffer));
    if (length <= 0 || !drone_synth_load(session_buffer, (unsigned)length)) return false;
    session_active = slot;
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) knob_mode[i] = KNOB_PAN;
    return true;
}

static uint32_t gesture_tick(uint32_t since)
{
    return (smcpad_millis() - since) / GESTURE_TICK_MS;
}

static void gesture(unsigned kind, unsigned strip, int value)
{
    if (recorder != REC_RECORDING) return;
    const uint32_t tick = gesture_tick(gesture_start);
    /* Full or at its longest: the next poll closes the loop. */
    if (gesture_count >= GESTURE_EVENTS || tick > 0xffffu) return;
    Gesture *g = &gestures[gesture_count++];
    g->tick = (uint16_t)tick;
    g->what = (uint8_t)(kind << 3 | (strip & 7u));
    g->value = (uint8_t)(value < 0 ? 0 : value > 255 ? 255 : value);
}

static void flush_faders(bool all)
{
    const uint32_t tick = gesture_tick(gesture_start);
    for (unsigned i = 0; i < DRONE_STRIPS && recorder == REC_RECORDING; ++i) {
        if (fader_pending[i] < 0 || fader_pending[i] == fader_recorded[i]) continue;
        if (!all && tick - fader_recorded_tick[i] < 2u) continue;
        fader_recorded[i] = fader_pending[i];
        fader_recorded_tick[i] = (uint16_t)tick;
        gesture(G_FADER, i, fader_pending[i]);
    }
}

/* Replayed faders go back to where the faders stand. */
static void return_faders(void)
{
    for (unsigned i = 0; i < DRONE_STRIPS; ++i)
        if (faders_replayed & (1u << i) && synth_enabled && !console_faders) drone_synth_fader(i, faders[i]);
    faders_replayed = faders_taken = 0;
}

static void start_playing(void)
{
    recorder = REC_PLAYING;
    play_start = smcpad_millis();
    gesture_next = 0;
    faders_replayed = faders_taken = 0;
}

static void close_recording(void)
{
    if (recorder != REC_RECORDING) return;
    flush_faders(true);
    recorder = REC_STOPPED;
    gesture_ticks = gesture_tick(gesture_start);
    if (gesture_ticks > 0xffffu) gesture_ticks = 0xffffu;
    if (!gesture_count) {
        recorder = REC_EMPTY;
        return;
    }
    if (!gesture_ticks) gesture_ticks = 1;
    start_playing();
}

static void start_recording(void)
{
    recorder = REC_RECORDING;
    gesture_start = smcpad_millis();
    gesture_count = 0;
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        fader_pending[i] = fader_recorded[i] = -1;
        fader_recorded_tick[i] = 0;
    }
}

static void clear_gestures(void)
{
    if (recorder == REC_PLAYING) return_faders();
    recorder = REC_EMPTY;
    gesture_count = 0;
    cleared_flash = true;
    cleared_at = smcpad_millis();
}

static void replay(const Gesture *g)
{
    const unsigned kind = g->what >> 3, strip = g->what & 7u;
    const int value = g->value;
    switch (kind) {
    case G_FADER:
        if (faders_taken & (1u << strip) || !synth_enabled || console_faders) break;
        drone_synth_fader(strip, (uint16_t)(value * 1023 / 255));
        faders_replayed |= (uint8_t)(1u << strip);
        break;
    case G_PAN: drone_synth_set_pan(strip, value - 64); break;
    case G_DEPTH: drone_synth_set_mod_depth(strip, value - 127); break;
    case G_GATE: drone_synth_set_gate(strip, value + 1); break;
    case G_LINK: drone_synth_set_link(strip, value); break;
    case G_HOLD: drone_synth_set_held(strip, value); break;
    case G_KEY: drone_synth_set_key((unsigned)value); break;
    case G_MASTER:
        if (strip == MASTER_VOLUME) drone_synth_set_volume(value);
        else if (strip == MASTER_FILTER) drone_synth_set_filter(value - 100);
        else drone_synth_set_reverb(strip - 1u, value);
        break;
    }
}

static void poll_recorder(void)
{
    const uint32_t now = smcpad_millis();
    if (record_down && !record_done && now - record_down_at >= GESTURE_CLEAR_MS) {
        record_done = true;
        if (recorder != REC_EMPTY) clear_gestures();
    }
    if (cleared_flash && now - cleared_at >= GESTURE_CLEARED_FLASH_MS) cleared_flash = false;
    if (recorder == REC_RECORDING) {
        flush_faders(false);
        if (gesture_count >= GESTURE_EVENTS || gesture_tick(gesture_start) >= 0xffffu) close_recording();
    }
    if (recorder != REC_PLAYING) return;
    uint32_t tick = gesture_tick(play_start);
    if (tick >= gesture_ticks) {
        /* The loop comes round: anything left plays now, then from the top. */
        while (gesture_next < gesture_count) replay(&gestures[gesture_next++]);
        play_start += gesture_ticks * GESTURE_TICK_MS;
        gesture_next = 0;
        tick = gesture_tick(play_start);
    }
    while (gesture_next < gesture_count && gestures[gesture_next].tick <= tick) replay(&gestures[gesture_next++]);
}

/* Pause: a tap steps the recorder on release, a hold empties it. */
static void record_button(bool down)
{
    if (down) {
        record_down = true;
        record_done = false;
        record_down_at = smcpad_millis();
        return;
    }
    if (!record_down) return;
    record_down = false;
    if (record_done) return;
    switch (recorder) {
    case REC_EMPTY: start_recording(); break;
    case REC_RECORDING: close_recording(); break;
    case REC_PLAYING:
        recorder = REC_STOPPED;
        return_faders();
        break;
    case REC_STOPPED: start_playing(); break;
    }
}

static int recorder_level(uint32_t now)
{
    if (cleared_flash) return (now / 60u) & 1u ? SMCMIXER_LED_OFF : SMCMIXER_LED_BRIGHT;
    switch (recorder) {
    case REC_RECORDING: return SMCMIXER_LED_BRIGHT;
    case REC_PLAYING: return (now / 300u) & 1u ? SMCMIXER_LED_OFF : SMCMIXER_LED_BRIGHT;
    case REC_STOPPED: return SMCMIXER_LED_DIM;
    default: return SMCMIXER_LED_OFF;
    }
}

/* Right held past the tap time starts a morph while it is still down. */
static void poll_right(void)
{
    if (right_down && !right_done && smcpad_millis() - right_down_at >= MORPH_HOLD_MS) {
        right_done = true;
        if (drone_synth_path() == DRONE_PATH_MIXED) {
            drone_synth_new_circuit(fresh_seed());
            flash_patch();
        } else {
            drone_synth_morph(fresh_seed(), MORPH_MS);
        }
        session_active = -1;
    }
}

/* The Bluetooth button held long enough switches Bluetooth while it is still down, so the light
 * changing confirms it. */
static void poll_bluetooth(void)
{
#if SMCPAD_BT_AUDIO
    if (!bluetooth_down) return;
    if (smcmixer_button(SMCMIXER_BTN_SHIFT) || smcmixer_button(SMCMIXER_BTN_PLAY)) {
        bluetooth_down = false;
    } else if (smcpad_millis() - bluetooth_down_at >= BLUETOOTH_HOLD_MS) {
        bluetooth_down = false;
        smcpad_a2dp_enable(!smcpad_a2dp_enabled());
    }
#endif
}

/* A slot held long enough is stored while it is still held, so the flash confirms it. */
static void poll_sessions(void)
{
    if (session_down >= 0 && !session_saved_on_press && smcpad_millis() - session_down_at >= SESSION_HOLD_MS) {
        session_saved_on_press = true;
        session_store(session_down);
    }
    if (session_flash >= 0 && smcpad_millis() - session_flash_at >= SESSION_FLASH_MS) session_flash = -1;
}

static void flash_patch(void)
{
    patch_flash_at = smcpad_millis();
    patch_flash = true;
}

void drone_audio_button(unsigned button, bool down, bool shift)
{
    if (button < 4 * DRONE_STRIPS) {
        const unsigned strip = button / 4, row = button % 4;
        /* links and holds belong to the circuits: strips 5-8 of the mixed path */
        const bool circuit = drone_synth_path() == DRONE_PATH_MIXED && strip >= DRONE_STRIPS / 2;
        if (row == SMCMIXER_ROW_REC) {
            /* Link toggles on release, unless the knob set the gate length meanwhile. */
            if (down) {
                link_down[strip] = circuit;
                link_turned[strip] = false;
            } else if (link_down[strip]) {
                link_down[strip] = false;
                if (circuit && !link_turned[strip]) {
                    drone_synth_set_link(strip, !drone_synth_link(strip));
                    gesture(G_LINK, strip, drone_synth_link(strip));
                }
            }
            return;
        }
        if (!down) return;
        if (row == SMCMIXER_ROW_MUTE) {
            knob_mode[strip] = KNOB_PAN;
        } else if (row == SMCMIXER_ROW_SOLO) {
            knob_mode[strip] = KNOB_MOD;
            if (shift) drone_synth_reroll_mod(strip, fresh_seed());
        } else if (circuit) {
            drone_synth_set_held(strip, !drone_synth_held(strip));
            gesture(G_HOLD, strip, drone_synth_held(strip));
        }
        return;
    }
    const int slot = session_slot(button);
    if (button == SMCMIXER_BTN_PAUSE) {
        if (!shift) record_button(down);
        return;
    }
    if (slot >= 0) {
        if (down && shift) {
            session_down = slot;
            session_down_at = smcpad_millis();
            session_saved_on_press = false;
        } else if (down) {
            if (button >= KEYBOARD_FIRST && button < KEYBOARD_FIRST + KEYBOARD_KEYS && drone_synth_key() >= 0) {
                drone_synth_set_key(button - KEYBOARD_FIRST);
                gesture(G_KEY, 0, (int)(button - KEYBOARD_FIRST));
            }
        } else if (session_down == slot) {
            session_down = -1;
            if (!session_saved_on_press && session_stored[drone_synth_path()][slot]) session_recall(slot);
        }
        return;
    }
    if (!down) {
        /* let go before the second is up: nothing happens */
        if (button == SMCMIXER_BTN_BLUETOOTH) bluetooth_down = false;
        if (button == SMCMIXER_BTN_RIGHT && right_down) {
            right_down = false;
            if (!right_done) {
                drone_synth_new_patch(fresh_seed());
                session_active = -1;
                flash_patch();
            }
        }
        return;
    }
    if (button == SMCMIXER_BTN_RIGHT) {
        if (shift) {
            drone_synth_switch_path(fresh_seed());
            session_active = -1;
            flash_patch();
            right_down = false;
        } else {
            right_down = true;
            right_done = false;
            right_down_at = smcpad_millis();
        }
        return;
    }
    /* Shift + Play belongs to the bootloader combination (Shift + Bluetooth + Play). */
    if (shift) return;
#if SMCPAD_BT_AUDIO
    /* Bluetooth, held: on searches for a speaker and connects, off lets go of it cleanly. */
    if (button == SMCMIXER_BTN_BLUETOOTH) {
        bluetooth_down = true;
        bluetooth_down_at = smcpad_millis();
        return;
    }
#endif
    /* Play: on when stopped or dying away, the release when running. */
    if (button == SMCMIXER_BTN_PLAY) {
        if (synth_enabled && !stopping) drone_audio_pause();
        else drone_audio_play(true);
    }
}

void drone_audio_encoder(unsigned encoder, int steps)
{
    /* The knobs' first reading after power-up arrives as a turn; it is not one. */
    if (encoder >= DRONE_STRIPS || smcpad_millis() < 500) return;
    if (smcmixer_button(SMCMIXER_BTN_SHIFT)) {
        if (encoder == DRONE_STRIPS - 1) {
            drone_synth_set_volume(drone_synth_volume() + steps * VOLUME_STEP);
            gesture(G_MASTER, MASTER_VOLUME, drone_synth_volume());
            verb_meter = METER_VOLUME;
            pan_meter_strip = -1;
            pan_meter_at = smcpad_millis();
            reverb_dirty = true;
            reverb_changed_at = pan_meter_at;
        } else if (encoder == DRONE_STRIPS - 2) {
            drone_synth_set_filter(drone_synth_filter() + steps * FILTER_STEP);
            gesture(G_MASTER, MASTER_FILTER, drone_synth_filter() + 100);
            verb_meter = METER_FILTER;
            pan_meter_strip = -1;
            pan_meter_at = smcpad_millis();
        } else if (encoder < DRONE_VERB_PARAMS) {
            drone_synth_set_reverb(encoder, drone_synth_reverb(encoder) + steps * REVERB_STEP);
            gesture(G_MASTER, encoder + 1u, drone_synth_reverb(encoder));
            verb_meter = (int)encoder;
            pan_meter_strip = -1;
            pan_meter_at = smcpad_millis();
            reverb_dirty = true;
            reverb_changed_at = pan_meter_at;
        }
        return;
    }
    if (link_down[encoder]) {
        /* Finer steps for short gates, coarser for long ones. */
        const int gate = drone_synth_gate(encoder);
        const int step = gate < 16 ? 1 : gate / 16;
        drone_synth_set_gate(encoder, gate + steps * step);
        gesture(G_GATE, encoder, drone_synth_gate(encoder) - 1);
        link_turned[encoder] = true;
        return;
    }
    if (knob_mode[encoder] == KNOB_PAN) {
        drone_synth_set_pan(encoder, drone_synth_pan(encoder) + steps);
        gesture(G_PAN, encoder, drone_synth_pan(encoder) + 64);
        pan_meter_strip = (int)encoder;
        verb_meter = -1;
        pan_meter_depth = false;
        pan_meter_at = smcpad_millis();
    } else {
        drone_synth_set_mod_depth(encoder, drone_synth_mod_depth(encoder) + steps);
        gesture(G_DEPTH, encoder, drone_synth_mod_depth(encoder) + 127);
        pan_meter_strip = (int)encoder;
        verb_meter = -1;
        pan_meter_depth = true;
        pan_meter_at = smcpad_millis();
    }
}

/* The pan meter: a dot moving from Record (hard left) to Left (hard right). Between two
 * buttons both light, so the centre shows as the middle two (Fast-forward and <<). */
static int bipolar_level(int value, int top, unsigned position)
{
    /* Worked out for the right half and mirrored, so left and right read alike: from the centre
     * (between buttons 4 and 5) to button 8 in quarter-button steps over 0 .. top. */
    const int distance = value < 0 ? (value < -top ? top : -value) : value;
    if (value < 0) position = PAN_METER_LEDS - 1u - position;
    const int x = 14 + (distance * 28 + top) / (2 * top);
    const int below = x / 4, quarter = x % 4;
    if ((int)position == below && quarter < 3) return SMCMIXER_LED_BRIGHT;
    if ((int)position == below + 1 && quarter > 0) return SMCMIXER_LED_BRIGHT;
    return SMCMIXER_LED_OFF;
}

static int pan_meter_level(unsigned position)
{
    return pan_meter_depth ? bipolar_level(drone_synth_mod_depth(pan_meter_strip), DRONE_MOD_MAX, position)
                           : bipolar_level(drone_synth_pan(pan_meter_strip), DRONE_PAN_MAX, position);
}

/* The plate's and the volume's bar: Record always lit, then one more button per 1/7 of the
 * range. The filter reads like the pan meter: the middle two at the centre, Record fully
 * low-pass, Left fully high-pass. */
static int verb_meter_level(unsigned position)
{
    if (verb_meter == METER_FILTER) return bipolar_level(drone_synth_filter(), 100, position);
    const int percent = verb_meter == METER_VOLUME ? drone_synth_volume() : drone_synth_reverb((unsigned)verb_meter);
    const int x = percent * 14 / 100;  /* half-button steps */
    if ((int)position * 2 <= x) return SMCMIXER_LED_BRIGHT;
    if ((int)position * 2 == x + 1) return SMCMIXER_LED_DIM;
    return SMCMIXER_LED_OFF;
}

void drone_audio_leds(void)
{
    /* Every 10 ms is plenty for the eye (the fastest blink is 50 ms); on every pass of the main
     * loop the 53 lights took time the Bluetooth encoder needs, and at 4 ms the old rhythm path
     * with the reverb ran out of real time. */
    static uint32_t updated_at;
    const uint32_t now = smcpad_millis();
    if (now - updated_at < 10u) return;
    updated_at = now;
    const bool mixed = drone_synth_path() == DRONE_PATH_MIXED;
    const bool shift_held = smcmixer_button(SMCMIXER_BTN_SHIFT);
    const int key = drone_synth_key();
    if (patch_flash && smcpad_millis() - patch_flash_at >= PATCH_FLASH_MS) patch_flash = false;
    if ((pan_meter_strip >= 0 || verb_meter >= 0) && smcpad_millis() - pan_meter_at >= PAN_METER_MS)
        pan_meter_strip = verb_meter = -1;
    for (int led = 0; led < SMCMIXER_NUM_LEDS; ++led) {
        int level = SMCMIXER_LED_OFF;
        if (led < 4 * DRONE_STRIPS) {
            const unsigned row = (unsigned)led % 4, mode = knob_mode[led / 4];
            if (row == SMCMIXER_ROW_MUTE)
                level = mode == KNOB_PAN ? SMCMIXER_LED_BRIGHT : SMCMIXER_LED_DIM;
            else if (row == SMCMIXER_ROW_SOLO)
                level = mode == KNOB_MOD ? SMCMIXER_LED_BRIGHT : SMCMIXER_LED_DIM;
            else if (mixed && led / 4 < DRONE_STRIPS / 2)
                level = SMCMIXER_LED_OFF;
            else if (mixed && row == SMCMIXER_ROW_REC)
                level = drone_synth_link(led / 4) ? SMCMIXER_LED_BRIGHT : SMCMIXER_LED_DIM;
            else if (mixed)
                level = drone_synth_held(led / 4) ? SMCMIXER_LED_BRIGHT : SMCMIXER_LED_DIM;
        } else if (pan_meter_strip >= 0 && led >= PAN_METER_FIRST && led < PAN_METER_FIRST + PAN_METER_LEDS) {
            level = pan_meter_level((unsigned)(led - PAN_METER_FIRST));
        } else if (verb_meter >= 0 && led >= PAN_METER_FIRST && led < PAN_METER_FIRST + PAN_METER_LEDS) {
            level = verb_meter_level((unsigned)(led - PAN_METER_FIRST));
        } else if (session_slot((unsigned)led) >= 0) {
            const int slot = session_slot((unsigned)led);
            if (slot == session_flash)
                level = ((smcpad_millis() - session_flash_at) / 50u) & 1u ? SMCMIXER_LED_OFF : SMCMIXER_LED_BRIGHT;
            else if (!shift_held && led == SMCMIXER_BTN_RECORD)
                level = SMCMIXER_LED_OFF;
            else if (!shift_held)
                level = key < 0 ? SMCMIXER_LED_OFF : led - KEYBOARD_FIRST == key ? SMCMIXER_LED_BRIGHT : SMCMIXER_LED_DIM;
            else
                level = slot == session_active ? SMCMIXER_LED_BRIGHT
                        : session_stored[mixed][slot] ? SMCMIXER_LED_DIM : SMCMIXER_LED_OFF;
        } else if (led == SMCMIXER_BTN_PLAY) {
            /* Lit while running, dim while dying away. */
            level = !synth_enabled ? SMCMIXER_LED_OFF : stopping ? SMCMIXER_LED_DIM : SMCMIXER_LED_BRIGHT;
        } else if (led == SMCMIXER_BTN_PAUSE) {
            level = recorder_level(now);
        } else if (led == SMCMIXER_BTN_RIGHT) {
            /* Steady dim in the drone path, a slow blink in the mixed path, a fast one while
             * morphing. */
            level = patch_flash ? SMCMIXER_LED_BRIGHT
                    : drone_synth_morphing() ? (now / 125u) & 1u ? SMCMIXER_LED_BRIGHT : SMCMIXER_LED_DIM
                    : mixed ? (now / 500u) & 1u ? SMCMIXER_LED_OFF : SMCMIXER_LED_BRIGHT
                    : SMCMIXER_LED_DIM;
        } else if (led == SMCMIXER_BTN_SHIFT) {
            level = shift_held ? SMCMIXER_LED_BRIGHT : SMCMIXER_LED_DIM;
#if SMCPAD_BT_AUDIO
        } else if (led == SMCMIXER_BTN_BLUETOOTH) {
            /* Off while Bluetooth is off, blinking while it looks for a speaker, bright while
             * one is playing. */
            level = !smcpad_a2dp_enabled() ? SMCMIXER_LED_OFF
                    : smcpad_a2dp_active() ? SMCMIXER_LED_BRIGHT
                    : (now / 250u) & 1u ? SMCMIXER_LED_BRIGHT : SMCMIXER_LED_OFF;
#endif
        }
        smcmixer_led_level(led, level);
    }
}

static void load_reverb(void)
{
    uint8_t stored[1 + DRONE_VERB_PARAMS];
    if (smcpad_store_read(STORE_KEY_REVERB, stored, sizeof(stored)) != (int)sizeof(stored) || stored[0] != REVERB_MAGIC)
        return;
    for (unsigned i = 0; i < DRONE_VERB_PARAMS; ++i) drone_synth_set_reverb(i, stored[1 + i]);
}

static void load_volume(void)
{
    uint8_t stored[2];
    if (smcpad_store_read(STORE_KEY_VOLUME, stored, sizeof(stored)) == (int)sizeof(stored) && stored[0] == VOLUME_MAGIC)
        drone_synth_set_volume(stored[1]);
    else
        drone_synth_set_volume(DRONE_VOLUME_DEFAULT);
}

static void poll_reverb_save(void)
{
    if (!reverb_dirty || smcpad_millis() - reverb_changed_at < REVERB_SAVE_MS) return;
    reverb_dirty = false;
    uint8_t stored[1 + DRONE_VERB_PARAMS] = {REVERB_MAGIC};
    for (unsigned i = 0; i < DRONE_VERB_PARAMS; ++i) stored[1 + i] = (uint8_t)drone_synth_reverb(i);
    smcpad_store_write(STORE_KEY_REVERB, stored, sizeof(stored));
    const uint8_t volume[2] = {VOLUME_MAGIC, (uint8_t)drone_synth_volume()};
    smcpad_store_write(STORE_KEY_VOLUME, volume, sizeof(volume));
}

void drone_audio_begin(void)
{
    load_reverb();
    load_volume();
    for (int slot = 0; slot < SESSION_SLOTS; ++slot) {
        int length;
        for (unsigned path = 0; path < 2; ++path) {
            length = smcpad_store_read(session_key(path, slot), session_buffer, sizeof(session_buffer));
            session_stored[path][slot] = length > 0 && drone_synth_session_valid(session_buffer, (unsigned)length) &&
                                         drone_synth_session_path(session_buffer) == path;
        }
    }
#if SMCPAD_BT_AUDIO
    smcpad_a2dp_begin();
#endif
}

void drone_audio_poll(void)
{
    poll_console();
    finish_pause();
    poll_sessions();
    poll_right();
    poll_bluetooth();
    poll_recorder();
    poll_reverb_save();
    const bool usb = smcpad_audio_space() >= BLOCK_FRAMES;
    bool bt = false;
#if SMCPAD_BT_AUDIO
    const uint32_t now = smcpad_micros();
    const bool active = smcpad_a2dp_active();
    const bool usb_clock = smcpad_audio_active();
    const bool bt_clock = active && !usb_clock;
    smcpad_a2dp_follow_usb(usb_clock);
    if (!bt_clock_running || !bt_clock) bt_last_block = now;
    bt_clock_running = bt_clock;

    if (bt_clock) {
        if (now - bt_last_block > BT_MAX_BACKLOG_US) bt_last_block = now - BT_MAX_BACKLOG_US;
        if (now - bt_last_block >= BLOCK_US) {
            bt_last_block += BLOCK_US;
            bt = smcpad_a2dp_queued() < BT_HIGH_WATER;
        }
    } else {
        bt = active && usb;
    }
#endif
    if (!usb && !bt) return;

    /* Synthesis advances once per source block, even with both outputs open. */
    int16_t pcm[BLOCK_FRAMES * 2];
    const int32_t tone_remaining = (int32_t)(tone_end - smcpad_millis());
    if (tone_remaining > 0 && tone_remaining <= TONE_MS) {
        fill_block(pcm, &tone_phase);
    } else {
        tone_phase = 0;
        const uint32_t started = smcpad_micros();
        drone_synth_render(pcm, BLOCK_FRAMES);
        const uint32_t elapsed = smcpad_micros() - started;
        if (elapsed > peak_render_us) peak_render_us = elapsed;
        if (elapsed > BLOCK_US) ++late_blocks;
        if (rendered_blocks == 1000000u) rendered_blocks = render_total_us = 0;
        render_total_us += elapsed;
        ++rendered_blocks;
    }

    if (usb) smcpad_audio_write(pcm, BLOCK_FRAMES);
#if SMCPAD_BT_AUDIO
    if (bt) smcpad_a2dp_write(pcm, BLOCK_FRAMES);
#endif
}
#endif
