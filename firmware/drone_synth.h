/* SPDX-License-Identifier: GPL-3.0-only
 * Dueler, a firmware for the M-VAVE SMC-Mixer. Copyright (c) 2026 Nuno Zimas. */
#ifndef DRONE_SYNTH_H
#define DRONE_SYNTH_H

#include <stdint.h>

enum {
    DRONE_STRIPS = 8, DRONE_SAMPLE_RATE = 24000,
    DRONE_MOD_SLOTS = 5,            /* modulation targets per strip, at most */
    DRONE_PAN_MIN = -64, DRONE_PAN_MAX = 63,
    DRONE_MOD_MIN = -127, DRONE_MOD_MAX = 127,  /* depth is bipolar: below 0 the modulation runs inverted */
    DRONE_PATH_DRONE = 0, DRONE_PATH_MIXED = 1,
    DRONE_GATE_MIN = 1, DRONE_GATE_MAX = 256,      /* ms a circuit's discharge keeps its gate open */
    DRONE_SESSION_BYTES = 256,
};

/* The fader sets output level, loop gain and cross-modulation send together. */
void drone_synth_fader(unsigned strip, uint16_t position);
void drone_synth_render(int16_t *interleaved, unsigned frames);

/* New drones from one of the recipes, drawn from seed. In the drone path the current sound fades
 * out over about 20 ms, the new one builds up from silence; in the mixed path only strips 1-4 do,
 * the circuits play on. Fader levels are kept. Returns the recipe. */
unsigned drone_synth_new_patch(uint32_t seed);
/* Same, but from the given recipe (console testing). A circuit recipe gives new circuits
 * (strips 5-8), switching to the mixed path if need be. */
unsigned drone_synth_new_patch_from(unsigned recipe, uint32_t seed);
/* Mixed path: new circuits on strips 5-8, the drones play on. Returns the circuit recipe. */
unsigned drone_synth_new_circuit(uint32_t seed);
unsigned drone_synth_circuit(void);     /* the mixed path's circuit recipe; 0xff in the drone path */
/* Metamorphosis, drone path only: glides from the playing patch into a new one over ms,
 * without silence. A knob turned meanwhile keeps its strip's pan or depth. A cut, a path switch
 * or a recall ends it. Returns the new recipe. */
unsigned drone_synth_morph(uint32_t seed, unsigned ms);
int drone_synth_morphing(void);
unsigned drone_synth_recipe(void);
unsigned drone_synth_recipe_count(void);
const char *drone_synth_recipe_name(unsigned recipe);

/* Per strip: pan -64 (left) .. 63 (right), modulation depth 0..127. */
void drone_synth_set_pan(unsigned strip, int pan);
int drone_synth_pan(unsigned strip);
void drone_synth_set_mod_depth(unsigned strip, int depth);
int drone_synth_mod_depth(unsigned strip);
/* Draws new modulation targets (two to five), their directions and the strip's LFO. */
void drone_synth_reroll_mod(unsigned strip, uint32_t seed);
/* Names of the strip's current modulation targets, joined by their directions. */
void drone_synth_describe_mod(unsigned strip, char *out, unsigned size);

/* Paths: drone (eight drone strips) and mixed (drones on 1-4, circuits on 5-8). Switching comes
 * back to what the other path played last. */
unsigned drone_synth_path(void);
unsigned drone_synth_switch_path(uint32_t seed);
unsigned drone_synth_recipe_path(unsigned recipe);

/* Circuit strips: charge shared with the strip to the right, gate held open, how long a
 * discharge keeps the gate open (DRONE_GATE_MIN..MAX ms); new circuits reset them to their own. */
void drone_synth_set_link(unsigned strip, int on);
int drone_synth_link(unsigned strip);
void drone_synth_set_held(unsigned strip, int on);
int drone_synth_held(unsigned strip);
void drone_synth_set_gate(unsigned strip, int gate);
int drone_synth_gate(unsigned strip);
/* Its discharge settings and counts, for the console. */
void drone_synth_describe_circuit(unsigned strip, char *out, unsigned size);
/* How many times the strip's oscillator has started since boot. */
uint32_t drone_synth_starts(unsigned strip);
/* Sessions: the path, the patch (as recipes and seeds, with redrawn modulation), the other path's
 * patch, pans, depths, links, holds and gates; not the faders. save returns the length written, 0 if
 * the patch is changing right now. load starts the change like a new patch and returns 0 for a
 * record it cannot read. */
unsigned drone_synth_save(void *out, unsigned size);
int drone_synth_session_valid(const void *data, unsigned length);
int drone_synth_load(const void *data, unsigned length);
unsigned drone_synth_session_path(const void *data);    /* of a valid record */

/* Pause's tail: with on, the output dies away over about 3.5 s while everything plays on; released is
 * true once it is silent. Off brings the output back in about 30 ms. */
/* Drone path: every patch has a root and a scale. The key (0..6) is the scale degree the
 * patch plays from: all voices move up by that many scale steps, one strip at a time over about
 * 3 s, each under its own short fade (no glide). -1 in the rhythm
 * path. describe_key gives "D dorian, key 3 (F)". */
void drone_synth_set_key(unsigned key);
int drone_synth_key(void);
void drone_synth_describe_key(char *out, unsigned size);
/* The plate reverb after both paths, each setting in percent: wet share, decay, damping (how fast
 * the tail darkens), motion (how much it sways). Mix 0 bypasses it. */
enum { DRONE_VERB_MIX, DRONE_VERB_DECAY, DRONE_VERB_DAMP, DRONE_VERB_MOTION, DRONE_VERB_PARAMS };
void drone_synth_set_reverb(unsigned param, int value);
int drone_synth_reverb(unsigned param);
/* The master stage, after both paths. Volume in percent: up to 50 clean (silence to +6 dB),
 * above it into saturation (+6 to +24 dB of drive). The DJ filter, -100..100: low-pass to the
 * left, high-pass to the right, off at 0. */
enum { DRONE_VOLUME_DEFAULT = 43 };
void drone_synth_set_volume(int percent);
int drone_synth_volume(void);
void drone_synth_set_filter(int percent);
int drone_synth_filter(void);
void drone_synth_release(int on);
int drone_synth_released(void);

#endif
