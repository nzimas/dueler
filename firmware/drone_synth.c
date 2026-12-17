/* SPDX-License-Identifier: GPL-3.0-only
 * Dueler, a firmware for the M-VAVE SMC-Mixer. Copyright (c) 2026 Nuno Zimas. */
#include "drone_synth.h"

#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include <stddef.h>

/* Each strip is an oscillator exciting a damped delay loop. The fader raises output level, loop
 * gain and the strip's send into the others together; near the top the loop gain passes unity
 * and soft saturation holds it. Strips phase-modulate and ring-modulate each other through two
 * routes taken from the previous sample, so the cyclic network stays causal.
 *
 * A patch is every strip's tuning plus the routes. Recipes draw patches with a character of
 * their own (a just chord, bell partials, a beating cluster, ...); within a recipe the seed picks
 * the root, intervals and colours. The faders are never touched by a patch: with every fader down
 * a new patch is silent until one comes up.
 *
 * Two paths share this engine. The drone path is the above on all eight strips. The mixed path
 * keeps drones on strips 1-4 and puts circuits on strips 5-8. A circuit strip runs on a store
 * of charge, the way a circuit powered only by what reaches it would. Nothing keeps time: its
 * gate opens on its own discharges, at random moments, or when what it hears from the other
 * strips grows loud enough to set it off, so one strip's burst can set off the next. While the
 * gate is open the fader sets how much charge it delivers; the strip also feeds on the sound it
 * hears, the way a no-input mixer's channels do. The oscillator draws on the charge while it
 * runs. As the charge falls the pitch sags and the voice thins; below a stop threshold the
 * oscillator stalls mid-cycle, and it restarts only above a higher start threshold. Surges of
 * charge reach the output and the delay loop through a high-pass, as thumps. A loop pushed past
 * its limit trips, like an overloaded channel: it cuts out for a few milliseconds and builds up
 * again from noise. Linked strips share charge, so a busy strip starves its neighbour and a
 * powered one half-wakes a silent one; the circuits also compete on the output bus. A strip
 * whose gate is held open charges and drains continuously and, starved, fires in bursts of its
 * own. The two halves hear each other both ways: each strip receives the strip opposite it. */

/* The firmware links with an inline threshold of 5, which would leave these helpers as calls in
 * the sample loop; they are forced inline. */
#define HOT static inline __attribute__((always_inline))
/* The two sample loops run from RAM. From flash they wait on the instruction cache, which the
 * Bluetooth stack keeps evicting: the charge loop could not keep up with real time. Host builds
 * (the offline checks) keep them in ordinary sections. */
#ifdef CONFIG_CPU_BR25
#define RAM_LOOP __attribute__((noinline, section(".volatile_ram_code")))
#else
#define RAM_LOOP __attribute__((noinline))
#endif
/* The strip loops stay rolled: unrolled eight times the render code no longer fits the
 * instruction cache, which it shares with the Bluetooth stack, and runs slower. */

enum { LINE_SIZE = 512, LINE_MASK = LINE_SIZE - 1, MIN_DELAY = 8, MAX_DELAY = 500 };
/* Fade-out before a patch change (about 21 ms) and fade-in after it (about 85 ms). */
enum { FADE_OUT_STEP = 64, FADE_IN_STEP = 16, MASTER_ONE = 32767 };
enum { FADE_STEADY, FADE_OUT, FADE_IN };

enum {
    T_PITCH, T_DELAY, T_DAMP, T_FEEDBACK, T_CROSS, T_TIMBRE, T_RING, T_NOISE, T_PAN, T_AMP,
    T_FORMANT, T_COUNT
};
static const char *const target_names[T_COUNT] = {
    "pitch", "delay", "damping", "feedback", "cross", "timbre", "ring", "noise", "pan",
    "tremolo", "formant",
};

typedef struct {
    uint32_t osc_step;      /* oscillator phase per sample, a full cycle is 2^32 */
    uint32_t delay_q8;      /* loop length in samples, Q8 */
    uint32_t drift_rate;    /* slow pitch wander, phase per sample */
    uint32_t lfo_step;      /* modulation LFO, phase per sample */
    uint16_t drift_amount;  /* pitch wander in step units per unit of the drift sine */
    int16_t damping;        /* Q12 one-pole coefficient inside the loop, higher is brighter */
    int16_t loop_base;      /* Q15 loop gain with the fader at the bottom */
    int16_t loop_push;      /* Q15 loop gain the fader adds at the top */
    int16_t cross;          /* Q4 phase-modulation index for audio from the other strips */
    int16_t timbre;         /* 0..255 oscillator self-modulation, sine towards saw */
    int16_t ring;           /* Q15 ring-modulation weight */
    int16_t noise;          /* noise amplitude */
    int16_t osc_level;      /* Q15 oscillator into the loop */
    int16_t knee;           /* soft saturation knee inside the loop */
    int16_t formant_f;      /* Q15 state-variable filter frequency coefficient */
    int16_t formant_q;      /* Q15 filter damping, lower is sharper */
    int16_t formant_mix;    /* Q15 share of the filtered voice */
    int16_t mix_damped, mix_driven, mix_osc;    /* Q15 voice mix */
    int8_t pan;
    uint8_t lfo_shape;      /* 0 sine, 1 gliding random */
    uint8_t mod_count;
    uint8_t mod_target[DRONE_MOD_SLOTS];
    int8_t mod_weight[DRONE_MOD_SLOTS];
    /* Circuit strips only. */
    uint16_t gate;          /* how long a discharge keeps the gate open, ms */
    uint16_t spark_ms;      /* mean time between the strip's own discharges, at full fader */
    int16_t sympathy;       /* how sudden a rise in what it hears sets it off; 0: deaf */
    int16_t absorb;         /* Q15 share of what it hears that turns into charge */
    int16_t trip_th;        /* a loop sample beyond this trips the strip for a few ms; 0: never */
    int16_t charge_k;       /* Q15 charging speed while the gate is open */
    int16_t leak_k;         /* Q15 leak while it is closed */
    int16_t drain_k;        /* how hard the running oscillator draws on the charge */
    int16_t start_th, stop_th;
    int16_t sag_floor;      /* Q15 pitch at zero charge, relative to full charge */
    int16_t supply;         /* Q12 charge target per unit of fader */
    int16_t thump_mix;      /* Q15 surges into the output */
    int16_t thump_exc;      /* Q15 surges into the delay loop */
    uint8_t thump_shift;    /* a surge fades over 2^n samples */
    uint8_t release_shift;  /* the voice stays audible over 2^n samples after its charge falls */
    /* With the gate held open the strip uses a second, slow-charging regime: the running
     * oscillator draws more than the supply gives, so it stalls, recharges and fires again.
     * Refilling takes longer the closer the fader's supply sits to the start threshold. */
    int16_t hold_charge_k, hold_drain_k;
    uint8_t held, link;     /* gate held open; charge shared with the strip to the right */
    /* Drone path: the voice's note as a degree of the patch's scale (counted from the root at
     * the bottom of the range) and its own intonation in cents off that note; the loop length
     * that goes with key 1. A key moves every degree up by the same number of scale steps. */
    uint8_t degree;
    int16_t cents;
    uint32_t delay0;
    uint8_t depth0;         /* modulation depth a new patch starts with (the wild recipes) */
} Voice;

typedef struct {
    Voice voice[DRONE_STRIPS];
    uint8_t route_a, route_b;   /* strip offsets of the two received sends */
    int8_t route_b_sign;
    uint8_t recipe;
    uint8_t path;               /* DRONE_PATH_DRONE or DRONE_PATH_MIXED */
    uint8_t split;              /* strips from here on are circuits: 8 in the drone path, 4 mixed */
    uint8_t circuit;            /* mixed: the circuits' recipe */
    int32_t makeup;             /* Q12 output gain, evens out loudness between recipes */
    int32_t circuit_makeup;     /* mixed: the same for the circuits */
    int16_t squeeze;            /* circuits: bus level at which competition halves their output */
    int16_t link_k;             /* circuits: Q15 charge flow between linked strips per sample */
    uint8_t tonal;              /* drone: the patch has a root, a scale and a key */
    uint8_t root, scale, key;   /* root 0..11 from C; key 0..6, the scale degree it plays from */
} Patch;

typedef struct {
    uint32_t phase, drift, lfo_phase;
    int32_t level_q20, target_q20;
    int32_t dc, damped, bp, lp, osc1, osc2;
    int32_t random_from, random_to;
    int32_t charge, env, surge, gate_left;
    uint32_t starts;        /* times the oscillator started, for the console */
    uint8_t running;
    int32_t spark_wait;     /* samples to the strip's next discharge of its own */
    int32_t heard, heard_slow;  /* level of what it receives, over about 1 ms and about 85 ms */
    int16_t trip, refractory;   /* samples left cut out after an overload; after a set-off */
    int16_t stop_at;            /* this run's stop threshold: the voice's, give or take 40 % */
    uint32_t sparks, sets_off, trips;  /* for the console */
    int16_t delay[LINE_SIZE];
} Strip;

/* Per-block values after modulation. */
typedef struct {
    uint32_t step, delay_q8;
    int32_t damping, loop_base, loop_push, cross, timbre, ring, noise, formant_f, amp, gl, gr;
    int32_t gate_samples, spark_mean;
} Control;

static Patch patch, pending;
static Strip strips[DRONE_STRIPS];
static Control control[DRONE_STRIPS];
static int8_t pan_user[DRONE_STRIPS];
static int8_t mod_depth[DRONE_STRIPS];      /* -127..127: a negative depth inverts every target */
static uint8_t held_user[DRONE_STRIPS], link_user[DRONE_STRIPS];
static uint16_t gate_user[DRONE_STRIPS];
static int32_t bus_env, bus_gain = 32767;
/* What each path last drew, to come back to it: the drones' recipe and seed for each path, and
 * the circuits' of the mixed path. */
static uint8_t path_recipe[2] = {0, 0xff};
static uint32_t path_seed[2];
static uint8_t path_key[2];
static uint8_t circuit_recipe = 0xff;
static uint32_t circuit_seed;
/* In the mixed path a new drone or a new circuit replaces only its own half: that half fades
 * out (16 ms), takes its new voices and fades back in (64 ms) while the other plays on. */
enum { HALF_DRONES = 1, HALF_CIRCUITS = 2, HALF_DOWN = 2048, HALF_UP = 512 };
static uint8_t half_leaving, half_coming;
static int32_t half_gain[2] = {32767, 32767};
/* A key change does not glide the pitch, and the drone as a whole never goes quiet: the strips
 * change one at a time, in a new random order each time, spread over about three seconds.
 * Each one dies away (about -30 dB in 55 ms), jumps to its new note down there, and swells back
 * in over about 200 ms while its loop follows, like a choir moving to a new chord voice by
 * voice. A key pressed again mid-way moves every strip on to the newest key. */
enum {
    KEY_SPREAD_MS = 2800, KEY_FALL_SHIFT = 4, KEY_FLOOR = 1024, KEY_RISE_SHIFT = 6,
    KEY_STEADY = 0, KEY_WAIT, KEY_FALL, KEY_RISE,
};
static uint32_t key_step[DRONE_STRIPS], key_delay[DRONE_STRIPS], key_random = 0x9b05688cu;
static uint16_t key_wait[DRONE_STRIPS];
static uint8_t key_phase[DRONE_STRIPS], key_gliding;
static int32_t key_amp[DRONE_STRIPS];
static void key_settle(bool now);
static int16_t sends[2][DRONE_STRIPS];
static unsigned head, send_bank;
static uint32_t noise_state = 0xb5e31771u, lfo_random = 0x6d2b79f5u, rng = 1, pattern_random = 0x2f6b1a3du;
static int32_t master = MASTER_ONE;
/* Pause lets the sound die away instead of cutting it: everything keeps playing, the circuits
 * included, while the output falls about 60 dB over 3.5 s, quickly at first. */
enum { RELEASE_SHIFT = 9, RELEASE_FLOOR = 32 };
static int32_t release_gain = MASTER_ONE;
static uint8_t releasing;
static uint8_t fade = FADE_STEADY;
static uint8_t loaded;

/* The duplicated endpoint lets interpolation cross the wrap without a branch. In RAM, the sample
 * loop's lookups skip the flash cache, which the Bluetooth stack keeps evicting. Not const is not
 * enough: a table nothing writes was moved to flash all the same (v0.9 lost 8 % that way), so it
 * names its section. */
#ifdef CONFIG_CPU_BR25
__attribute__((section(".data")))
#endif
static int16_t sine_cycle[] = {
    0, 804, 1608, 2410, 3212, 4011, 4808, 5602, 6393, 7179,
    7962, 8739, 9512, 10278, 11039, 11793, 12539, 13279, 14010, 14732,
    15446, 16151, 16846, 17530, 18204, 18868, 19519, 20159, 20787, 21403,
    22005, 22594, 23170, 23731, 24279, 24811, 25329, 25832, 26319, 26790,
    27245, 27683, 28105, 28510, 28898, 29268, 29621, 29956, 30273, 30571,
    30852, 31113, 31356, 31580, 31785, 31971, 32137, 32285, 32412, 32521,
    32609, 32678, 32728, 32757, 32767, 32757, 32728, 32678, 32609, 32521,
    32412, 32285, 32137, 31971, 31785, 31580, 31356, 31113, 30852, 30571,
    30273, 29956, 29621, 29268, 28898, 28510, 28105, 27683, 27245, 26790,
    26319, 25832, 25329, 24811, 24279, 23731, 23170, 22594, 22005, 21403,
    20787, 20159, 19519, 18868, 18204, 17530, 16846, 16151, 15446, 14732,
    14010, 13279, 12539, 11793, 11039, 10278, 9512, 8739, 7962, 7179,
    6393, 5602, 4808, 4011, 3212, 2410, 1608, 804, 0, -804,
    -1608, -2410, -3212, -4011, -4808, -5602, -6393, -7179, -7962, -8739,
    -9512, -10278, -11039, -11793, -12539, -13279, -14010, -14732, -15446, -16151,
    -16846, -17530, -18204, -18868, -19519, -20159, -20787, -21403, -22005, -22594,
    -23170, -23731, -24279, -24811, -25329, -25832, -26319, -26790, -27245, -27683,
    -28105, -28510, -28898, -29268, -29621, -29956, -30273, -30571, -30852, -31113,
    -31356, -31580, -31785, -31971, -32137, -32285, -32412, -32521, -32609, -32678,
    -32728, -32757, -32767, -32757, -32728, -32678, -32609, -32521, -32412, -32285,
    -32137, -31971, -31785, -31580, -31356, -31113, -30852, -30571, -30273, -29956,
    -29621, -29268, -28898, -28510, -28105, -27683, -27245, -26790, -26319, -25832,
    -25329, -24811, -24279, -23731, -23170, -22594, -22005, -21403, -20787, -20159,
    -19519, -18868, -18204, -17530, -16846, -16151, -15446, -14732, -14010, -13279,
    -12539, -11793, -11039, -10278, -9512, -8739, -7962, -7179, -6393, -5602,
    -4808, -4011, -3212, -2410, -1608, -804, 0,
};

HOT int32_t sine(uint32_t phase)
{
    const unsigned i = phase >> 24;
    const int32_t y = sine_cycle[i];
    const int32_t fraction = (phase >> 16) & 255u;
    return y + (((sine_cycle[i + 1] - y) * fraction) >> 8);
}

HOT int32_t limit(int32_t sample, int32_t knee, int32_t ceiling)
{
    const int32_t magnitude = sample < 0 ? -sample : sample;
    if (magnitude <= knee) return sample;
    int32_t compressed = knee + ((magnitude - knee) >> 2);
    if (compressed > ceiling) compressed = ceiling;
    return sample < 0 ? -compressed : compressed;
}

HOT int32_t clamp(int32_t value, int32_t low, int32_t high)
{
    return value < low ? low : value > high ? high : value;
}

/* 2^(x / 4096) for x in Q12, in Q12; good to about 0.1 % (a quadratic for the fraction). */
static int32_t exp2_q12(int32_t x)
{
    int32_t whole = x >> 12;
    const int32_t f = x & 4095;
    /* 2^f ~ 1 + 0.6565 f + 0.3435 f^2 on [0, 1) */
    int32_t y = 4096 + ((f * 2689) >> 12) + ((((f * f) >> 12) * 1407) >> 12);
    if (whole >= 0) return whole > 18 ? 0x7fffffff : y << whole;
    return whole < -12 ? 0 : y >> -whole;
}

/* The master volume: 0..50 % clean, from silence up to +6 dB at the middle; 50..100 % pushes
 * from +6 to +24 dB into a soft saturation (a tanh), denser rather than only louder. */
static int32_t volume_q12 = 4096, drive_q8;
static uint8_t volume_pct = DRONE_VOLUME_DEFAULT;

HOT int32_t master_shape(int32_t x)
{
    x = clamp(x, -262143, 262143);      /* far past the ceiling either way; keeps products in range */
    if (!drive_q8) return limit((x * volume_q12) >> 12, 12000, 24000);
    /* to Q12 of 24000, the saturation's unit */
    int32_t t = (((x * drive_q8) >> 8) * 175) >> 10;
    t = clamp(t, -3 * 4096, 3 * 4096);
    const int32_t t2 = (t * t) >> 12;
    /* tanh(t) ~ t (27 + t^2) / (27 + 9 t^2) */
    const int32_t y = (t * (27 * 4096 + t2)) / (27 * 4096 + 9 * t2);
    return (y * 28000) >> 12;
}

/* ------------------------------------------------------------------ patch drawing */

static uint32_t random32(void)
{
    rng ^= rng << 13;
    rng ^= rng >> 17;
    rng ^= rng << 5;
    return rng;
}

static int32_t between(int32_t low, int32_t high)
{
    return low + (int32_t)(random32() % (uint32_t)(high - low + 1));
}

/* 2^(k/12) in Q16 */
static const uint32_t semitone_q16[12] = {
    65536, 69433, 73562, 77936, 82570, 87480, 92682, 98193, 104032, 110218, 116772, 123715,
};

/* Frequencies are in millihertz while a patch is drawn. */
static uint32_t log_between(uint32_t low_mhz, unsigned semitones)
{
    const unsigned k = (unsigned)between(0, (int32_t)semitones);
    const uint32_t f = (uint32_t)(((uint64_t)low_mhz * semitone_q16[k % 12]) >> 16);
    return f << (k / 12);
}

static uint32_t times(uint32_t mhz, uint32_t ratio_q16)
{
    return (uint32_t)(((uint64_t)mhz * ratio_q16) >> 16);
}

/* 1 cent is about 1/1731 of the frequency. */
static uint32_t detune(uint32_t mhz, int cents)
{
    return (uint32_t)((int64_t)mhz + (int64_t)mhz * cents / 1731);
}

static uint32_t hz_step(uint32_t mhz)
{
    return (uint32_t)(((uint64_t)mhz << 32) / (DRONE_SAMPLE_RATE * 1000ull));
}

static uint32_t period_q8(uint32_t mhz)
{
    if (mhz < 1000) mhz = 1000;
    return (uint32_t)(((uint64_t)DRONE_SAMPLE_RATE * 1000u * 256u) / mhz);
}

/* Octaves keep the loop's harmonics aligned with the note when it has to be folded into range. */
static uint32_t fit_delay(uint32_t delay_q8)
{
    while (delay_q8 > (MAX_DELAY << 8)) delay_q8 >>= 1;
    while (delay_q8 < (MIN_DELAY << 8)) delay_q8 <<= 1;
    return delay_q8;
}

/* Q15 coefficient for the state-variable filter: 2 sin(pi f / fs), about 2 pi f / fs. */
static int16_t formant_coefficient(uint32_t mhz)
{
    uint32_t c = (uint32_t)(((uint64_t)mhz * 205887u) / (DRONE_SAMPLE_RATE * 1000u));
    return (int16_t)clamp((int32_t)c, 600, 16000);
}

static void set_pitch(Voice *v, uint32_t mhz)
{
    v->osc_step = hz_step(mhz);
}

/* Relative pitch wander: depth 255 is about 1.5 %. */
static void set_drift(Voice *v, unsigned depth)
{
    const uint64_t amount = (uint64_t)v->osc_step * depth * 15u / (255u * 1000u * 32767u);
    v->drift_amount = (uint16_t)(amount ? (amount > 60000 ? 60000 : amount) : 1);
}

static void draw_lfo(Voice *v)
{
    v->lfo_step = hz_step(log_between(40, 72));     /* 0.04 .. 2.6 Hz */
    v->lfo_shape = (uint8_t)between(0, 1);
}

static void draw_mod(Voice *v)
{
    v->mod_count = (uint8_t)between(2, DRONE_MOD_SLOTS);
    for (unsigned n = 0; n < v->mod_count; ++n) {
        uint8_t target;
        bool used;
        do {
            target = (uint8_t)between(0, T_COUNT - 1);
            used = false;
            for (unsigned m = 0; m < n; ++m) used |= v->mod_target[m] == target;
        } while (used);
        v->mod_target[n] = target;
        const int8_t weight = (int8_t)between(48, 127);
        v->mod_weight[n] = between(0, 1) ? weight : (int8_t)-weight;
    }
    draw_lfo(v);
}

static void shuffle(uint32_t *values, unsigned count)
{
    for (unsigned i = count - 1; i > 0; --i) {
        const unsigned j = (unsigned)between(0, (int32_t)i);
        const uint32_t t = values[i];
        values[i] = values[j];
        values[j] = t;
    }
}

/* What every recipe starts from: the original engine's balance, with random spread and routes. */
static void defaults(Patch *p)
{
    const int width = between(36, 64);
    p->route_a = (uint8_t)between(1, 7);
    do p->route_b = (uint8_t)between(1, 7); while (p->route_b == p->route_a);
    p->route_b_sign = between(0, 1) ? 1 : -1;
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        memset(v, 0, sizeof(*v));
        v->damping = (int16_t)between(1400, 3400);
        v->loop_base = 20500;
        v->loop_push = 16384;
        v->cross = (int16_t)between(48, 128);
        v->ring = (int16_t)(i < 4 ? 8192 : 16384);
        v->noise = 64;
        v->osc_level = 2048;
        v->knee = (int16_t)(10400 - (int32_t)i * 520);
        v->formant_f = formant_coefficient((uint32_t)between(400, 1500) * 1000u);
        v->formant_q = 8000;
        v->mix_damped = 16384;
        v->mix_driven = 8192;
        v->mix_osc = 2048;
        v->drift_rate = (uint32_t)between(4000, 40000);
        /* Alternate sides, opposite strips (i and i + 4) apart. */
        const int side = ((i ^ (i >> 2)) & 1) ? 1 : -1;
        v->pan = (int8_t)clamp(side * between(width / 2, width), DRONE_PAN_MIN, DRONE_PAN_MAX);
        draw_mod(v);
    }
}

static void finish(Patch *p, unsigned drift_low, unsigned drift_high)
{
    for (unsigned i = 0; i < DRONE_STRIPS; ++i)
        set_drift(&p->voice[i], (unsigned)between((int32_t)drift_low, (int32_t)drift_high));
}

/* 0: the first engine's sound, the one this firmware boots with. */
static void recipe_origin(Patch *p)
{
    static const struct { uint16_t delay, hz, damping; uint8_t cross; int8_t pan; } t[DRONE_STRIPS] = {
        {487,  53, 1350, 3, -40}, {397,  79, 1590, 4, 24}, {311, 101, 1870, 4, -12}, {241, 147, 2120, 5, 44},
        {173, 211, 2450, 5,  40}, {127, 283, 2750, 6, -24}, { 89, 367, 3020, 7, 12}, { 59, 509, 3410, 8, -44},
    };
    defaults(p);
    p->route_a = 7;
    p->route_b = 4;
    p->route_b_sign = -1;
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        v->delay_q8 = (uint32_t)t[i].delay << 8;
        set_pitch(v, t[i].hz * 1000u);
        v->damping = (int16_t)t[i].damping;
        v->cross = (int16_t)(t[i].cross * 16);
        v->pan = t[i].pan;
        v->drift_rate = 19001u + i * 3389u;
        v->drift_amount = (uint16_t)(3 + i);
    }
}

/* Just-intonation chords over a low root, the loops tuned to their notes, vowel formants. */
static void recipe_choir(Patch *p)
{
    static const uint32_t chords[4][DRONE_STRIPS] = {
        {65536, 81920, 98304, 131072, 163840, 196608, 245760, 262144},   /* major */
        {65536, 78643, 98304, 131072, 157286, 196608, 235930, 262144},   /* minor */
        {65536, 73728, 98304, 131072, 147456, 196608, 262144, 294912},   /* sus */
        {65536, 98304, 131072, 196608, 262144, 393216, 98304, 131072},   /* open fifths */
    };
    static const uint16_t vowels[] = {300, 400, 550, 700, 850, 1050, 1300};
    defaults(p);
    const uint32_t root = log_between(55000, 12);
    const uint32_t *chord = chords[between(0, 3)];
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        const uint32_t f = detune(times(root, chord[i]), between(-4, 4));
        set_pitch(v, f);
        v->delay_q8 = fit_delay(period_q8(f) * (uint32_t)between(1, 3));
        v->damping = (int16_t)between(1800, 3000);
        v->timbre = (int16_t)between(10, 60);
        v->cross = (int16_t)between(16, 48);
        v->ring = (int16_t)between(2000, 8000);
        v->osc_level = (int16_t)between(2048, 4096);
        v->formant_f = formant_coefficient(vowels[between(0, 6)] * 1000u);
        v->formant_q = (int16_t)between(4000, 9000);
        v->formant_mix = (int16_t)between(12000, 22000);
    }
    finish(p, 60, 140);
}

/* Struck-metal partials (circular plate and bar modes), bright short loops, strong ring. */
static void recipe_bells(Patch *p)
{
    uint32_t partials[DRONE_STRIPS] = {65536, 180617, 354156, 585433, 104464, 139985, 196608, 273285};
    defaults(p);
    shuffle(partials + 1, DRONE_STRIPS - 1);
    const uint32_t base = log_between(150000, 17);
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        uint32_t f = times(base, partials[i]);
        while (f > 3000000) f >>= 1;
        set_pitch(v, f);
        v->delay_q8 = (uint32_t)between(23, 260) << 8 | (uint32_t)between(0, 255);
        v->damping = (int16_t)between(3200, 4000);
        v->ring = (int16_t)between(14000, 26000);
        v->cross = (int16_t)between(48, 120);
        v->timbre = (int16_t)between(0, 20);
        v->loop_base = (int16_t)between(18000, 21000);
        v->loop_push = (int16_t)between(14000, 20000);
        v->formant_mix = (int16_t)between(0, 6000);
    }
    finish(p, 5, 30);
}

/* One pitch spread over a few cents in unison and octaves: slow beating and phasing. */
static void recipe_beating(Patch *p)
{
    static const uint32_t octaves[DRONE_STRIPS] = {65536, 65536, 65536, 65536, 131072, 131072, 32768, 131072};
    defaults(p);
    const uint32_t centre = log_between(60000, 24);
    const int spread = between(6, 25);
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        uint32_t f = detune(times(centre, octaves[i]), between(-spread, spread));
        if (f < 30000) f <<= 1;
        set_pitch(v, f);
        v->delay_q8 = fit_delay(period_q8(f) * (uint32_t)between(1, 4));
        v->timbre = (int16_t)between(20, 90);
        v->cross = (int16_t)between(24, 64);
        v->pan = (int8_t)((i & 1) ? between(30, 63) : -between(30, 64));
    }
    finish(p, 120, 255);
}

/* Noise blown across short, nearly self-oscillating loops: whistles, breath, wind in pipes. */
static void recipe_wind(Patch *p)
{
    static const uint32_t pentatonic[5] = {65536, 73728, 81920, 98304, 109227};
    defaults(p);
    const uint32_t root = log_between(300000, 12);
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        uint32_t f = times(root, pentatonic[between(0, 4)]) << between(0, 1);
        set_pitch(v, f >> between(2, 4));
        v->delay_q8 = fit_delay(period_q8(f));
        v->noise = (int16_t)between(1500, 4500);
        v->osc_level = (int16_t)between(0, 800);
        v->loop_base = (int16_t)between(23000, 26500);
        v->loop_push = (int16_t)between(8000, 12000);
        v->damping = (int16_t)between(1500, 3800);
        v->formant_f = formant_coefficient((uint32_t)between(500, 2000) * 1000u);
        v->formant_q = (int16_t)between(3000, 7000);
        v->formant_mix = (int16_t)between(16000, 28000);
        v->cross = (int16_t)between(8, 32);
        v->ring = (int16_t)between(0, 4000);
    }
    finish(p, 20, 80);
}

/* Very low roots with gritty self-modulated oscillators heard directly, dark loops above them. */
static void recipe_sub(Patch *p)
{
    static const uint32_t ratios[DRONE_STRIPS] = {65536, 65536, 131072, 131072, 196608, 98304, 262144, 393216};
    defaults(p);
    const uint32_t root = log_between(27000, 9);
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        const uint32_t f = detune(times(root, ratios[i]), between(-6, 6));
        set_pitch(v, f);
        v->delay_q8 = fit_delay(period_q8(f));
        v->damping = (int16_t)between(400, 1300);
        v->timbre = (int16_t)between(40, 120);
        v->cross = (int16_t)between(32, 80);
        v->knee = (int16_t)between(7000, 9000);
        v->osc_level = (int16_t)between(4096, 8192);
        v->mix_osc = (int16_t)between(4096, 8192);
    }
    finish(p, 30, 90);
}

/* Unrelated pitches and lengths, strong cross-modulation: a network that never settles. */
static void recipe_chaos(Patch *p)
{
    defaults(p);
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        set_pitch(v, log_between(40000, 52));
        v->delay_q8 = (uint32_t)between(16, 480) << 8;
        v->cross = (int16_t)between(120, 255);
        v->timbre = (int16_t)between(60, 255);
        v->ring = (int16_t)between(16000, 32000);
        v->loop_push = (int16_t)between(18000, 24000);
        v->damping = (int16_t)between(1500, 3800);
    }
    finish(p, 40, 200);
}

/* Harmonic series stacks on one root, every loop tuned to the root: a reedy organ. */
static void recipe_organ(Patch *p)
{
    static const uint8_t series[3][DRONE_STRIPS] = {
        {1, 2, 3, 4, 5, 6, 8, 10}, {1, 3, 5, 7, 9, 11, 13, 15}, {1, 2, 4, 8, 3, 6, 12, 16},
    };
    defaults(p);
    const uint32_t root = log_between(50000, 16);
    const uint8_t *h = series[between(0, 2)];
    const bool shared = between(0, 1);
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        uint32_t f = root * h[i];
        while (f > 3000000) f >>= 1;
        set_pitch(v, f);
        v->delay_q8 = fit_delay(period_q8(shared ? root : f));
        v->timbre = (int16_t)between(40, 140);
        v->cross = (int16_t)between(8, 32);
        v->ring = (int16_t)between(0, 3000);
        v->formant_mix = (int16_t)between(0, 10000);
    }
    finish(p, 10, 40);
}

/* Notes from an equal division of the octave other than twelve. */
static void recipe_edo(Patch *p)
{
    static const struct { uint8_t steps; uint32_t step_q16; } edo[] = {
        {5, 75281}, {7, 72489}, {9, 70922}, {11, 69853}, {13, 69092}, {17, 68226}, {19, 67944}, {22, 67624},
    };
    defaults(p);
    const unsigned e = (unsigned)between(0, 7);
    const uint32_t root = log_between(60000, 19);
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        uint32_t f = root;
        const int k = between(0, 2 * edo[e].steps);
        for (int n = 0; n < k; ++n) f = times(f, edo[e].step_q16);
        set_pitch(v, f);
        v->delay_q8 = fit_delay(period_q8(f) * (uint32_t)between(1, 2));
        v->timbre = (int16_t)between(0, 80);
        v->formant_mix = (int16_t)between(0, 14000);
    }
    finish(p, 20, 100);
}

/* High pentatonic partials on bright short loops, touched by a little noise. */
static void recipe_glass(Patch *p)
{
    static const uint32_t scale[DRONE_STRIPS] = {65536, 73728, 81920, 98304, 109227, 131072, 147456, 163840};
    defaults(p);
    const uint32_t base = log_between(500000, 13);
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        const uint32_t f = times(base, scale[i]);
        set_pitch(v, f);
        v->delay_q8 = fit_delay(period_q8(f) * (uint32_t)between(1, 4));
        v->damping = (int16_t)between(3600, 4050);
        v->noise = (int16_t)between(30, 200);
        v->timbre = (int16_t)between(0, 15);
        v->cross = (int16_t)between(16, 40);
        v->ring = (int16_t)between(4000, 12000);
        v->formant_f = formant_coefficient((uint32_t)between(1500, 3000) * 1000u);
        v->formant_mix = (int16_t)between(0, 8000);
    }
    finish(p, 5, 30);
}

/* Two roots a tense interval apart, four strips each, cross-modulating across the divide. */
static void recipe_two_worlds(Patch *p)
{
    static const uint32_t intervals[] = {92160, 69905, 98304, 122880, 114688};  /* 45/32 16/15 3/2 15/8 7/4 */
    uint32_t harmonics[DRONE_STRIPS] = {1, 2, 3, 4, 1, 2, 3, 4};
    defaults(p);
    shuffle(harmonics, 4);
    shuffle(harmonics + 4, 4);
    const uint32_t a = log_between(45000, 17);
    const uint32_t b = times(a, intervals[between(0, 4)]);
    p->route_a = 4;
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        const uint32_t f = (i < 4 ? a : b) * harmonics[i];
        set_pitch(v, f);
        v->delay_q8 = fit_delay(period_q8(f));
        v->cross = (int16_t)between(64, 160);
        v->timbre = (int16_t)between(30, 120);
        v->pan = (int8_t)(i < 4 ? -between(20, 64) : between(20, 63));
    }
    finish(p, 20, 90);
}

/* Rich low tones through sharp formant filters that single out harmonics: overtone singing. */
static void recipe_throat(Patch *p)
{
    static const uint32_t ratios[DRONE_STRIPS] = {65536, 65536, 131072, 131072, 196608, 262144, 98304, 65536};
    defaults(p);
    const uint32_t root = log_between(55000, 10);
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        const uint32_t f = detune(times(root, ratios[i]), between(-3, 3));
        set_pitch(v, f);
        v->delay_q8 = fit_delay(period_q8(root));
        v->timbre = (int16_t)between(120, 220);
        v->cross = (int16_t)between(16, 48);
        v->formant_f = formant_coefficient(root * (uint32_t)between(5, 16));
        v->formant_q = (int16_t)between(2500, 4500);
        v->formant_mix = (int16_t)between(24000, 32000);
    }
    finish(p, 20, 60);
}


/* ------------------------------------------------------------------ wild drone recipes */

/* Modulation a wild recipe starts with: the given targets, an LFO between low and high Hz (in
 * mHz), and a depth already turned up (the knob still sets it). */
static void wild_mod(Voice *v, const uint8_t *targets, unsigned count, uint32_t low_mhz, unsigned semitones,
                     unsigned depth_low, unsigned depth_high)
{
    v->mod_count = (uint8_t)count;
    for (unsigned n = 0; n < count; ++n) {
        v->mod_target[n] = targets[n];
        const int8_t weight = (int8_t)between(70, 127);
        v->mod_weight[n] = between(0, 1) ? weight : (int8_t)-weight;
    }
    v->lfo_step = hz_step(log_between(low_mhz, semitones));
    v->lfo_shape = (uint8_t)between(0, 1);
    v->depth0 = (uint8_t)between((int32_t)depth_low, (int32_t)depth_high);
}

/* Loops driven into their saturation: low knees, high feedback, the clipped loop heard directly.
 * Octaves and fifths on a low root grind against each other. */
static void recipe_rust(Patch *p)
{
    static const uint32_t ratios[DRONE_STRIPS] = {65536, 98304, 131072, 65536, 196608, 131072, 262144, 98304};
    static const uint8_t targets[] = {T_FEEDBACK, T_DAMP};
    defaults(p);
    const uint32_t root = log_between(38000, 14);
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        const uint32_t f = detune(times(root, ratios[i]), between(-12, 12));
        set_pitch(v, f);
        v->delay_q8 = fit_delay(period_q8(f) * (uint32_t)between(1, 2));
        v->loop_base = (int16_t)between(24000, 27500);
        v->loop_push = (int16_t)between(18000, 26000);
        v->knee = (int16_t)between(3500, 6000);
        v->damping = (int16_t)between(2600, 3900);
        v->timbre = (int16_t)between(80, 170);
        v->cross = (int16_t)between(64, 140);
        v->osc_level = (int16_t)between(4096, 8192);
        v->mix_damped = (int16_t)between(4000, 9000);
        v->mix_driven = (int16_t)between(16000, 24000);
        v->mix_osc = (int16_t)between(0, 3000);
        if (between(0, 1)) wild_mod(v, targets, 2, 100, 36, 20, 50);
    }
    finish(p, 40, 120);
}

/* A cloud of close, fast-wobbling tones ring-modulating each other: insects, a swarm. */
static void recipe_swarm(Patch *p)
{
    static const uint8_t targets[] = {T_PITCH, T_AMP, T_RING};
    defaults(p);
    const uint32_t centre = log_between(260000, 19);
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        const uint32_t f = detune(centre << (i == 3 || i == 6), between(-45, 45));
        set_pitch(v, f);
        v->delay_q8 = fit_delay(period_q8(f) * (uint32_t)between(1, 3));
        v->ring = (int16_t)between(22000, 32000);
        v->cross = (int16_t)between(100, 200);
        v->timbre = (int16_t)between(20, 90);
        v->osc_level = (int16_t)between(4096, 8192);
        v->mix_osc = (int16_t)between(6000, 12000);
        v->damping = (int16_t)between(2800, 3800);
        wild_mod(v, targets, (unsigned)between(1, 3), 5000, 22, 35, 80);
        v->lfo_shape = 1;
    }
    finish(p, 60, 200);
}

/* Hiss through sharp, wandering formants, with high tones beating against each other: a
 * shortwave set between stations. */
static void recipe_shortwave(Patch *p)
{
    static const uint8_t targets[] = {T_FORMANT, T_PITCH, T_NOISE};
    defaults(p);
    const uint32_t carrier = log_between(700000, 24);
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        const uint32_t f = i & 1 ? detune(carrier, between(-30, 30)) : log_between(90000, 30);
        set_pitch(v, f);
        v->delay_q8 = (uint32_t)between(9, 200) << 8 | (uint32_t)between(0, 255);
        v->noise = (int16_t)between(2500, 6000);
        v->ring = (int16_t)between(12000, 30000);
        v->cross = (int16_t)between(40, 160);
        v->osc_level = (int16_t)between(1024, 4096);
        v->formant_f = formant_coefficient((uint32_t)between(500, 3500) * 1000u);
        v->formant_q = (int16_t)between(1200, 3000);
        v->formant_mix = (int16_t)between(22000, 30000);
        v->damping = (int16_t)between(2000, 3900);
        wild_mod(v, targets, (unsigned)between(1, 2), 300, 40, 40, 90);
    }
    finish(p, 30, 120);
}

/* Low roots with the oscillators' self-modulation and cross-modulation near their limits:
 * an industrial growl. */
static void recipe_grind(Patch *p)
{
    static const uint32_t ratios[DRONE_STRIPS] = {65536, 65536, 131072, 98304, 196608, 65536, 131072, 262144};
    static const uint8_t targets[] = {T_TIMBRE, T_CROSS};
    defaults(p);
    const uint32_t root = log_between(30000, 12);
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        const uint32_t f = detune(times(root, ratios[i]), between(-20, 20));
        set_pitch(v, f);
        v->delay_q8 = fit_delay(period_q8(f));
        v->timbre = (int16_t)between(170, 255);
        v->cross = (int16_t)between(150, 255);
        v->ring = (int16_t)between(10000, 26000);
        v->knee = (int16_t)between(5000, 7500);
        v->damping = (int16_t)between(700, 2200);
        v->osc_level = (int16_t)between(6000, 10000);
        v->mix_osc = (int16_t)between(5000, 10000);
        v->mix_driven = (int16_t)between(10000, 16000);
        if (between(0, 2)) wild_mod(v, targets, 2, 200, 30, 25, 60);
    }
    finish(p, 30, 150);
}

/* Loops fed back past the point of singing on their own, held by their saturation, their
 * lengths bent by a slow wobble: feedback howls tuned to the scale. */
static void recipe_howl(Patch *p)
{
    static const uint8_t targets[] = {T_DELAY, T_DAMP};
    defaults(p);
    const uint32_t root = log_between(110000, 24);
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        const uint32_t f = log_between(root, 24);
        set_pitch(v, f);
        v->delay_q8 = fit_delay(period_q8(f));
        v->loop_base = (int16_t)between(27500, 30000);
        v->loop_push = (int16_t)between(6000, 12000);
        v->knee = (int16_t)between(5500, 8500);
        v->damping = (int16_t)between(2400, 3800);
        v->osc_level = (int16_t)between(300, 1500);
        v->noise = (int16_t)between(100, 600);
        v->cross = (int16_t)between(16, 64);
        v->mix_damped = (int16_t)between(12000, 20000);
        v->mix_driven = (int16_t)between(4000, 10000);
        v->mix_osc = 0;
        wild_mod(v, targets, (unsigned)between(1, 2), 60, 36, 15, 45);
    }
    finish(p, 20, 80);
}

/* Very short loops, maximum cross-modulation and stuttering random modulation at audio-ish
 * rates: circuit-bent bleeps and glitches. */
static void recipe_bent(Patch *p)
{
    static const uint8_t targets[] = {T_PITCH, T_DELAY, T_TIMBRE, T_AMP};
    defaults(p);
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        set_pitch(v, log_between(80000, 48));
        v->delay_q8 = (uint32_t)between(8, 70) << 8 | (uint32_t)between(0, 255);
        v->cross = (int16_t)between(160, 255);
        v->timbre = (int16_t)between(0, 255);
        v->ring = (int16_t)between(16000, 32000);
        v->loop_push = (int16_t)between(16000, 24000);
        v->damping = (int16_t)between(3000, 4000);
        v->knee = (int16_t)between(6000, 9000);
        wild_mod(v, targets, (unsigned)between(2, 4), 8000, 24, 40, 100);
        v->lfo_shape = 1;
    }
    finish(p, 40, 255);
}

/* Chords on a worn tape: deep wow and flutter in the loop lengths, hiss, dulled highs. */
static void recipe_tape(Patch *p)
{
    static const uint32_t chords[3][DRONE_STRIPS] = {
        {65536, 98304, 131072, 163840, 196608, 245760, 262144, 327680},
        {65536, 78643, 98304, 131072, 157286, 196608, 235930, 262144},
        {65536, 73728, 98304, 110592, 131072, 147456, 196608, 221184},
    };
    static const uint8_t targets[] = {T_DELAY, T_PITCH};
    defaults(p);
    const uint32_t root = log_between(55000, 12);
    const uint32_t *chord = chords[between(0, 2)];
    const uint32_t wow = log_between(150, 24);
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        const uint32_t f = detune(times(root, chord[i]), between(-8, 8));
        set_pitch(v, f);
        v->delay_q8 = fit_delay(period_q8(f) * (uint32_t)between(1, 3));
        v->damping = (int16_t)between(600, 1600);
        v->noise = (int16_t)between(200, 700);
        v->timbre = (int16_t)between(30, 100);
        v->osc_level = (int16_t)between(3000, 6000);
        v->mix_osc = (int16_t)between(3000, 6000);
        wild_mod(v, targets, 2, 150, 0, 30, 70);
        v->lfo_step = hz_step(wow);             /* every strip on the same capstan */
        v->lfo_shape = 0;
    }
    finish(p, 150, 255);
}

/* ------------------------------------------------------------------ rhythm recipes */

/* hits spread as evenly as they go over 16 steps, turned by rotate */
/* ------------------------------------------------------------------ circuit recipes */

/* What every circuit recipe starts from: struck loops that ring and die, a quiet oscillator
 * heard directly, ordinary charge behaviour, discharges a few times a second at full fader, and
 * most strips set off by what they hear. Only strips 5-8 of a draw are played. */
static void circuit_defaults(Patch *p)
{
    defaults(p);
    p->path = DRONE_PATH_MIXED;
    p->squeeze = (int16_t)between(5000, 14000);
    p->link_k = (int16_t)between(100, 1200);
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        v->gate = (uint16_t)between(8, 60);
        v->spark_ms = (uint16_t)between(250, 1800);
        v->sympathy = (int16_t)(between(0, 99) < 60 ? between(1500, 6000) : 0);
        v->absorb = (int16_t)between(0, 2500);
        v->trip_th = 0;
        v->charge_k = (int16_t)between(400, 3000);
        v->leak_k = (int16_t)between(6, 40);
        v->drain_k = (int16_t)between(6, 40);
        v->start_th = (int16_t)between(9000, 16000);
        v->stop_th = (int16_t)(v->start_th * between(40, 75) / 100);
        v->sag_floor = (int16_t)between(8000, 26000);
        v->supply = (int16_t)between(4096, 6144);
        v->thump_mix = (int16_t)between(2000, 9000);
        v->thump_exc = (int16_t)between(2000, 10000);
        v->thump_shift = (uint8_t)between(4, 7);
        v->release_shift = (uint8_t)between(8, 11);
        v->loop_base = (int16_t)between(24000, 30500);
        v->loop_push = (int16_t)between(0, 4000);
        v->cross = (int16_t)between(16, 96);
        v->timbre = (int16_t)between(0, 60);
        v->ring = (int16_t)between(2000, 12000);
        v->noise = (int16_t)between(32, 200);
        v->osc_level = (int16_t)between(2048, 6144);
        v->mix_osc = (int16_t)between(4096, 8192);
        v->mix_damped = (int16_t)between(12000, 16384);
        v->mix_driven = (int16_t)between(4096, 8192);
        v->knee = 12000;
        v->formant_mix = 0;
        v->hold_charge_k = (int16_t)between(3, 16);
        v->hold_drain_k = (int16_t)(2 * v->hold_charge_k + between(6, 30));
        v->held = 0;
        v->link = 0;
    }
    for (int n = between(0, 2); n > 0; --n) p->voice[between(4, 7)].link = 1;
}

static void tune(Voice *v, uint32_t mhz, unsigned periods)
{
    set_pitch(v, mhz);
    v->delay_q8 = fit_delay(period_q8(mhz) * periods);
}

/* Sparks: bright, noisy crackles in short discharges, each strip quick to set off the next. */
static void recipe_sparks(Patch *p)
{
    circuit_defaults(p);
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        tune(v, log_between(400000, 36), 1);
        v->noise = (int16_t)between(1500, 5000);
        v->timbre = (int16_t)between(60, 160);
        v->gate = (uint16_t)between(2, 10);
        v->spark_ms = (uint16_t)between(80, 500);
        v->sympathy = (int16_t)between(1200, 4000);
        v->thump_mix = (int16_t)between(8000, 16000);
        v->drain_k = (int16_t)between(40, 120);
        v->sag_floor = (int16_t)between(20000, 28000);
        v->damping = (int16_t)between(3200, 4000);
    }
    for (int n = between(1, 3); n > 0; --n) p->voice[between(4, 7)].link = 1;
    finish(p, 20, 80);
}

/* Drops: bright self-modulated tones through formants that fall as their charge runs out, now
 * and then, rarely in step. */
static void recipe_drops(Patch *p)
{
    circuit_defaults(p);
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        tune(v, log_between(200000, 24), 1);
        v->timbre = (int16_t)between(40, 120);
        v->formant_f = formant_coefficient((uint32_t)between(400, 2500) * 1000u);
        v->formant_q = (int16_t)between(2500, 6000);
        v->formant_mix = (i & 1) ? 0 : (int16_t)between(18000, 30000);
        v->sag_floor = (int16_t)between(12000, 22000);
        v->gate = (uint16_t)between(4, 20);
        v->spark_ms = (uint16_t)between(300, 2500);
        v->sympathy = (int16_t)(between(0, 99) < 30 ? between(3000, 7000) : 0);
    }
    finish(p, 10, 40);
}

/* Metal: inharmonic strikes that ring long, and set their neighbours ringing in sympathy. */
static void recipe_metal(Patch *p)
{
    circuit_defaults(p);
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        set_pitch(v, log_between(300000, 36));
        v->delay_q8 = (uint32_t)between(12, 120) << 8 | (uint32_t)between(0, 255);
        v->damping = (int16_t)between(3600, 4000);
        v->loop_base = (int16_t)between(28500, 31000);
        v->ring = (int16_t)between(14000, 28000);
        v->cross = (int16_t)between(64, 180);
        v->noise = (int16_t)between(200, 1500);
        v->gate = (uint16_t)between(4, 16);
        v->sag_floor = (int16_t)between(24000, 30000);
        v->spark_ms = (uint16_t)between(500, 3000);
        v->sympathy = (int16_t)between(2000, 5000);
        /* long rings fed by a drone add up: metal takes little of what it hears */
        v->absorb = (int16_t)between(0, 600);
        v->cross = (int16_t)between(32, 120);
    }
    finish(p, 5, 30);
}

/* Breath: noise blown through formants in long, slow-charging gusts. */
static void recipe_breath(Patch *p)
{
    circuit_defaults(p);
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        tune(v, log_between(90000, 36), 1);
        v->noise = (int16_t)between(3000, 6000);
        v->osc_level = (int16_t)between(0, 1000);
        v->mix_osc = (int16_t)between(0, 2048);
        v->formant_f = formant_coefficient((uint32_t)between(300, 2500) * 1000u);
        v->formant_q = (int16_t)between(3000, 7000);
        v->formant_mix = (i & 1) ? (int16_t)between(16000, 28000) : 0;
        v->gate = (uint16_t)between(80, 250);
        v->charge_k = (int16_t)between(200, 800);
        v->spark_ms = (uint16_t)between(600, 3000);
        v->loop_base = (int16_t)between(18000, 24000);
        v->sag_floor = (int16_t)between(16000, 26000);
    }
    finish(p, 20, 80);
}

/* Motors: low circuits mostly left running, stalling and restarting at rates of their own,
 * many of them sharing charge. */
static void recipe_motors(Patch *p)
{
    circuit_defaults(p);
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        tune(v, log_between(35000, 36), 1);
        v->timbre = (int16_t)between(80, 200);
        v->held = between(0, 99) < 70;
        v->start_th = (int16_t)between(6000, 14000);
        v->stop_th = (int16_t)(v->start_th * between(25, 55) / 100);
        v->hold_charge_k = (int16_t)between(2, 24);
        v->hold_drain_k = (int16_t)(2 * v->hold_charge_k + between(4, 40));
        v->link = between(0, 99) < 50;
        v->spark_ms = (uint16_t)between(800, 3000);
    }
    finish(p, 20, 100);
}

/* Feedback: no-input loops. Each loop sits at the edge of running away, feeds on what it hears,
 * and trips when it overloads: it cuts out for a few milliseconds and builds up again from
 * noise, the crackle of an overdriven mixer channel. */
static void recipe_feedback(Patch *p)
{
    circuit_defaults(p);
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        tune(v, log_between(150000, 48), 1);
        v->loop_base = (int16_t)between(30500, 32000);
        v->loop_push = (int16_t)between(4000, 9000);
        v->damping = (int16_t)between(1500, 3800);
        v->osc_level = (int16_t)between(0, 800);
        v->noise = (int16_t)between(100, 600);
        v->absorb = (int16_t)between(3000, 8000);
        v->trip_th = (int16_t)between(5000, 9000);
        v->knee = 14000;
        v->held = between(0, 99) < 50;
        v->sympathy = 0;
        v->spark_ms = (uint16_t)between(400, 2000);
        v->gate = (uint16_t)between(30, 150);
    }
    finish(p, 10, 60);
}

/* Earth: deep thumps and rumbles, big surges, pitch that sinks a long way as the charge goes. */
static void recipe_earth(Patch *p)
{
    circuit_defaults(p);
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        tune(v, log_between(28000, 18), 1);
        v->sag_floor = (int16_t)between(4000, 10000);
        v->thump_mix = (int16_t)between(12000, 20000);
        v->thump_exc = (int16_t)between(8000, 16000);
        v->gate = (uint16_t)between(20, 90);
        v->spark_ms = (uint16_t)between(700, 3500);
        v->loop_base = (int16_t)between(22000, 28000);
        v->damping = (int16_t)between(800, 2000);
        v->mix_osc = 8192;
    }
    finish(p, 5, 20);
}

/* Glass: high, glassy pings, cross-modulated, quick to answer each other. */
static void recipe_glass_circuit(Patch *p)
{
    circuit_defaults(p);
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        tune(v, log_between(1000000, 24), between(1, 2));
        v->ring = (int16_t)between(10000, 24000);
        v->cross = (int16_t)between(80, 200);
        v->damping = (int16_t)between(3600, 4000);
        v->loop_base = (int16_t)between(28000, 31000);
        v->sag_floor = (int16_t)between(26000, 30000);
        v->gate = (uint16_t)between(2, 8);
        v->spark_ms = (uint16_t)between(300, 2000);
        v->sympathy = (int16_t)between(2500, 6000);
    }
    finish(p, 5, 30);
}

typedef void (*Recipe)(Patch *);
enum {
    /* The wild drones (QA.md, v0.9): at about -28.4 dBFS at 70 % with their starting modulation;
     * shortwave at -30, as its formants open up towards the top of the faders. */
    RUST_MAKEUP = 2835, SWARM_MAKEUP = 2007, SHORTWAVE_MAKEUP = 16130, GRIND_MAKEUP = 2007,
    HOWL_MAKEUP = 3867, BENT_MAKEUP = 3956, TAPE_MAKEUP = 2769,
    /* The circuits (QA.md, build 14): their four strips alone at about -32 dBFS at 70 %. */
    SPARKS_MAKEUP = 13285, DROPS_MAKEUP = 31145, METAL_MAKEUP = 25905, BREATH_MAKEUP = 34545,
    MOTORS_MAKEUP = 37444, FEEDBACK_MAKEUP = 16725, EARTH_MAKEUP = 16919, GLASS_MAKEUP = 25906,
};
/* Makeup gains (Q12) were measured offline: every recipe at about origin's loudness with all
 * faders at 70 %, averaged over seeds. */
/* Flags: ON_RIGHT, Right and the morph may draw it (the others only by name: the console and
 * sessions); SNAP, a drone recipe of melodic notes, each pulled into the scale (tonal() below).
 * Drone recipes come first (sessions keep recipe numbers: before build 14 the wild drones came
 * after eleven rhythm recipes, 23..29, and are read as 12..18). */
enum { ON_RIGHT = 1, SNAP = 4 };
static const struct { Recipe draw; const char *name; int32_t makeup; uint8_t path, flags; } recipes[] = {
    {recipe_origin, "origin", 6532, 0, 0}, {recipe_choir, "choir", 4181, 0, ON_RIGHT | SNAP},
    {recipe_bells, "bells", 5161, 0, ON_RIGHT}, {recipe_beating, "beating", 1846, 0, ON_RIGHT},
    {recipe_wind, "wind", 20818, 0, ON_RIGHT | SNAP}, {recipe_sub, "sub", 1770, 0, ON_RIGHT},
    {recipe_chaos, "chaos", 5250, 0, ON_RIGHT | SNAP}, {recipe_organ, "organ", 3171, 0, ON_RIGHT},
    {recipe_edo, "edo", 3385, 0, ON_RIGHT}, {recipe_glass, "glass", 2455, 0, ON_RIGHT | SNAP},
    {recipe_two_worlds, "two worlds", 3208, 0, ON_RIGHT}, {recipe_throat, "throat", 15256, 0, ON_RIGHT},
    {recipe_rust, "rust", RUST_MAKEUP, 0, ON_RIGHT | SNAP}, {recipe_swarm, "swarm", SWARM_MAKEUP, 0, ON_RIGHT},
    {recipe_shortwave, "shortwave", SHORTWAVE_MAKEUP, 0, ON_RIGHT}, {recipe_grind, "grind", GRIND_MAKEUP, 0, ON_RIGHT},
    {recipe_howl, "howl", HOWL_MAKEUP, 0, ON_RIGHT | SNAP}, {recipe_bent, "bent", BENT_MAKEUP, 0, ON_RIGHT},
    {recipe_tape, "tape", TAPE_MAKEUP, 0, ON_RIGHT | SNAP},
    /* the circuits, strips 5-8 of the mixed path */
    {recipe_sparks, "sparks", SPARKS_MAKEUP, 1, ON_RIGHT}, {recipe_drops, "drops", DROPS_MAKEUP, 1, ON_RIGHT},
    {recipe_metal, "metal", METAL_MAKEUP, 1, ON_RIGHT}, {recipe_breath, "breath", BREATH_MAKEUP, 1, ON_RIGHT},
    {recipe_motors, "motors", MOTORS_MAKEUP, 1, ON_RIGHT}, {recipe_feedback, "feedback", FEEDBACK_MAKEUP, 1, ON_RIGHT},
    {recipe_earth, "earth", EARTH_MAKEUP, 1, ON_RIGHT}, {recipe_glass_circuit, "glass circuit", GLASS_MAKEUP, 1, ON_RIGHT},
};
enum { RECIPES = sizeof(recipes) / sizeof(recipes[0]) };

/* A session: the patch as recipe and seed, what was redrawn of its modulation, and what the
 * panel changed. Faders are not part of it: they stay where they are. */
/* Version 2 (build 14) names its path and keeps the mixed path's circuits; version 1 records
 * of the drone path still load (their wild drones renumbered), the old rhythm path's do not. */
enum { SESSION_MAGIC = 0x53534431u /* "SSD1" */, SESSION_VERSION = 2, SESSION_V1_BYTES = 212 };
typedef struct {
    int8_t pan;
    int8_t depth;           /* sessions stored before v0.9 hold 0..127 */
    uint8_t held, link;
    uint16_t gate;
    uint8_t lfo_shape, mod_count;
    uint32_t lfo_step;
    uint8_t mod_target[DRONE_MOD_SLOTS];
    int8_t mod_weight[DRONE_MOD_SLOTS];
} SessionStrip;
typedef struct {
    uint32_t magic;
    uint8_t version, recipe, other_recipe, key;     /* key: 0 in sessions stored before keys */
    uint32_t seed, other_seed;
    uint16_t bpm;                   /* version 1: the rhythm path's tempo, unused */
    uint8_t other_key, reserved;
    SessionStrip strip[DRONE_STRIPS];
    /* version 2 */
    uint8_t path, circuit, reserved2[2];
    uint32_t circuit_seed;
} SessionRecord;
_Static_assert(sizeof(SessionRecord) <= DRONE_SESSION_BYTES, "a session must fit its slot");
/* A recalled session's panel values, applied with its patch once the old one has faded out. */
static SessionRecord restore;
static uint8_t restoring;

/* A strip starts its new voice from silence, with the voice's own panel values. */
static void reset_strip(unsigned i, const Voice *v)
{
    Strip *s = &strips[i];
    s->dc = s->damped = s->bp = s->lp = s->osc1 = s->osc2 = 0;
    s->random_from = s->random_to = 0;
    memset(s->delay, 0, sizeof(s->delay));
    s->charge = s->env = s->surge = s->gate_left = 0;
    s->running = 0;
    s->spark_wait = (int32_t)(v->spark_ms * (DRONE_SAMPLE_RATE / 1000u) * (i + 1u) / 8u) + 1;
    s->heard = s->heard_slow = 0;
    s->trip = s->refractory = 0;
    s->stop_at = v->stop_th;
    s->sparks = s->sets_off = s->trips = s->starts = 0;
    pan_user[i] = v->pan;
    mod_depth[i] = (int8_t)v->depth0;
    held_user[i] = v->held;
    link_user[i] = v->link;
    gate_user[i] = v->gate;
}

/* The mixed path, one half: its voices and what goes with them. */
static void apply_half(const Patch *p, unsigned half)
{
    const unsigned first = half == HALF_DRONES ? 0 : p->split, end = half == HALF_DRONES ? p->split : DRONE_STRIPS;
    for (unsigned i = first; i < end; ++i) {
        patch.voice[i] = p->voice[i];
        reset_strip(i, &p->voice[i]);
        sends[0][i] = sends[1][i] = 0;
    }
    if (half == HALF_DRONES) {
        patch.recipe = p->recipe;
        patch.makeup = p->makeup;
        patch.tonal = p->tonal;
        patch.root = p->root;
        patch.scale = p->scale;
        patch.key = p->key;
        patch.route_b = p->route_b;
        patch.route_b_sign = p->route_b_sign;
    } else {
        patch.circuit = p->circuit;
        patch.circuit_makeup = p->circuit_makeup;
        patch.squeeze = p->squeeze;
        patch.link_k = p->link_k;
        bus_env = 0;
    }
}

static void apply(const Patch *p)
{
    patch = *p;
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) reset_strip(i, &p->voice[i]);
    if (restoring) {
        restoring = 0;
        for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
            const SessionStrip *r = &restore.strip[i];
            pan_user[i] = (int8_t)clamp(r->pan, DRONE_PAN_MIN, DRONE_PAN_MAX);
            mod_depth[i] = (int8_t)clamp(r->depth, DRONE_MOD_MIN, DRONE_MOD_MAX);
            held_user[i] = r->held != 0;
            link_user[i] = r->link != 0;
            gate_user[i] = r->gate ? (uint16_t)clamp(r->gate, DRONE_GATE_MIN, DRONE_GATE_MAX) : 0;
        }
    }
    bus_env = 0;
    bus_gain = 32767;
    memset(sends, 0, sizeof(sends));
}

/* Scales for the drone path, as the semitones above the root. Modes, the classic quantizer
 * scales of modular firmwares, Japanese and Indian scales, a few symmetric ones. */
static const struct { const char *name; uint16_t notes; } scales[] = {
    {"major", 0xab5}, {"dorian", 0x6ad}, {"phrygian", 0x5ab}, {"lydian", 0xad5}, {"mixolydian", 0x6b5},
    {"minor", 0x5ad}, {"locrian", 0x56b}, {"harmonic minor", 0x9ad}, {"melodic minor", 0xaad},
    {"lydian dominant", 0x6d5}, {"altered", 0x55b}, {"phrygian dominant", 0x5b3}, {"hungarian minor", 0x9cd},
    {"double harmonic", 0x9b3}, {"neapolitan minor", 0x9ab}, {"neapolitan major", 0xaab}, {"enigmatic", 0xd53},
    {"persian", 0x973}, {"gypsy", 0x5cd}, {"ukrainian dorian", 0x6cd}, {"todi", 0x9cb}, {"marva", 0xad3},
    {"purvi", 0x9d3}, {"major pentatonic", 0x295}, {"minor pentatonic", 0x4a9}, {"blues", 0x4e9},
    {"whole tone", 0x555}, {"hirajoshi", 0x18d}, {"in-sen", 0x4a3}, {"iwato", 0x463}, {"kumoi", 0x28d},
    {"yo", 0x2a5}, {"pelog", 0x18b}, {"egyptian", 0x4a5}, {"prometheus", 0x655}, {"augmented", 0x999},
    {"diminished", 0x6db}, {"bebop dominant", 0xeb5}, {"spanish", 0x57b},
};
enum { SCALES = sizeof(scales) / sizeof(scales[0]), REF_MHZ = 8176 /* C-1 */ };
static const char *const note_names[12] = {"C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"};

static unsigned scale_size(unsigned scale)
{
    return (unsigned)__builtin_popcount(scales[scale].notes);
}

/* The semitone of scale note n (n counted from 0) within its octave. */
static unsigned scale_note(unsigned scale, unsigned n)
{
    const uint16_t bits = scales[scale].notes;
    for (unsigned k = 0; k < 12; ++k)
        if (bits & (1u << k) && n-- == 0) return k;
    return 0;
}

/* Semitones above the reference root of a scale degree, any octave. */
static unsigned degree_semitones(unsigned scale, unsigned degree)
{
    const unsigned size = scale_size(scale);
    return degree / size * 12u + scale_note(scale, degree % size);
}

static uint32_t root_step(unsigned root)
{
    return hz_step(times(REF_MHZ, semitone_q16[root % 12]));
}

/* Cents above the reference root. Only while a patch is drawn: it divides. */
static int32_t cents_above(uint32_t step, uint32_t ref)
{
    if (step <= ref) return 0;
    uint64_t base = ref;
    int32_t octaves = 0;
    while ((uint64_t)step >= base * 2 && octaves < 14) base *= 2, ++octaves;
    unsigned k = 0;
    while (k < 11 && ((base * semitone_q16[k + 1]) >> 16) <= step) ++k;
    const uint64_t note = (base * semitone_q16[k]) >> 16;
    int32_t fine = (int32_t)(((uint64_t)step - note) * 1731u / note);
    if (fine > 99) fine = 99;
    return octaves * 1200 + (int32_t)k * 100 + fine;
}

/* The oscillator step of a note given in cents above the reference root. */
static uint32_t cents_step(uint32_t ref, int32_t cents)
{
    if (cents < 0) cents = 0;
    const unsigned octaves = (unsigned)cents / 1200u, rest = (unsigned)cents % 1200u;
    uint64_t step = ((uint64_t)ref << octaves) * semitone_q16[rest / 100u] >> 16;
    step += step * (rest % 100u) / 1731u;
    const uint64_t top = hz_step(10000000);     /* 10 kHz, well under the 12 kHz limit */
    return (uint32_t)(step > top ? top : step);
}

static uint32_t voice_step(const Patch *p, const Voice *v, unsigned key)
{
    return cents_step(root_step(p->root), (int32_t)degree_semitones(p->scale, v->degree + key) * 100 + v->cents);
}

/* Every voice and its loop at the given key, either at once or as the targets of a glide. */
static void key_values(const Patch *p, unsigned key, uint32_t *step, uint32_t *delay)
{
    for (unsigned i = 0; i < p->split; ++i) {
        const Voice *v = &p->voice[i];
        const uint32_t home = voice_step(p, v, 0), there = voice_step(p, v, key);
        step[i] = there;
        delay[i] = fit_delay((uint32_t)((uint64_t)v->delay0 * home / (there ? there : 1)));
    }
}

static void set_key_now(Patch *p, unsigned key)
{
    if (!p->tonal) return;
    uint32_t step[DRONE_STRIPS], delay[DRONE_STRIPS];
    p->key = (uint8_t)key;
    key_values(p, key, step, delay);
    for (unsigned i = 0; i < p->split; ++i) {
        p->voice[i].osc_step = step[i];
        p->voice[i].delay_q8 = delay[i];
    }
}

/* A drone patch gets a root and a scale. The whole patch first moves (at most a tritone) so that
 * its first voice sits on the root. Recipes of melodic notes (SNAP) then have each voice pulled to
 * the nearest note of the scale, keeping up to 30 cents of its own intonation (just intervals,
 * slow beating); the others keep their intervals as drawn (partials, harmonic series, other
 * divisions of the octave) and move as a block. Loops tuned to a note follow it. */
static void tonal(Patch *p, bool snap)
{
    p->tonal = 1;
    p->root = (uint8_t)between(0, 11);
    p->scale = (uint8_t)between(0, SCALES - 1);
    p->key = 0;
    const uint32_t ref = root_step(p->root);
    const unsigned size = scale_size(p->scale);
    const int32_t first = cents_above(p->voice[0].osc_step, ref);
    const int32_t home = (first + 600) / 1200 * 1200;
    const int32_t shift = home - first;
    const unsigned home_degree = (unsigned)(home / 1200) * size;
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &p->voice[i];
        const uint32_t old_step = v->osc_step;
        int32_t c = cents_above(old_step, ref) + shift;
        if (c < 0) c = 0;
        if (snap) {
            const int32_t n = (c + 50) / 100;
            int32_t fine = c - n * 100;
            fine = clamp(fine, -30, 30);
            /* the nearest scale note, looking an octave either side */
            const int32_t octave = n / 12;
            int32_t best = -1, best_distance = 1000;
            for (int32_t o = octave - 1; o <= octave + 1; ++o) {
                if (o < 0) continue;
                for (unsigned j = 0; j < size; ++j) {
                    const int32_t note = o * 12 + (int32_t)scale_note(p->scale, j);
                    const int32_t distance = note > n ? note - n : n - note;
                    if (distance < best_distance) best_distance = distance, best = o * (int32_t)size + (int32_t)j;
                }
            }
            v->degree = (uint8_t)clamp(best, 0, 255);
            v->cents = (int16_t)fine;
        } else {
            v->degree = (uint8_t)home_degree;
            v->cents = (int16_t)(c - home);
        }
        /* moved as a block, the filters move with it (throat's picks out harmonics of the root) */
        if (!snap) {
            const uint64_t moved = (uint64_t)v->formant_f * voice_step(p, v, 0) / (old_step ? old_step : 1);
            v->formant_f = (int16_t)clamp((int32_t)(moved > 16000 ? 16000 : moved), 600, 16000);
        }
        v->osc_step = voice_step(p, v, 0);
        v->delay_q8 = v->delay0 = fit_delay((uint32_t)((uint64_t)v->delay_q8 * old_step / (v->osc_step ? v->osc_step : 1)));
    }
}

/* A patch is its recipe and seed: the same pair always draws the same patch, which is how
 * sessions and the path memory keep it. Seed 0 is the boot draw. */
static void generate(Patch *p, unsigned recipe, uint32_t seed)
{
    rng = seed ? seed : 0x9e3779b9u;
    for (unsigned i = 0; seed && i < 4; ++i) random32();
    memset(p, 0, sizeof(*p));
    recipes[recipe].draw(p);
    if (recipes[recipe].path == DRONE_PATH_DRONE) tonal(p, recipes[recipe].flags & SNAP);
    p->recipe = (uint8_t)recipe;
    p->path = DRONE_PATH_DRONE;
    p->split = DRONE_STRIPS;
    p->makeup = recipes[recipe].makeup;
}

/* The mixed path: a drone recipe's strips 1-4 and a circuit recipe's strips 5-8. Each strip
 * receives the strip opposite it (route a is 4), so the drones hear the circuits and the
 * circuits the drones; route b stays the drone recipe's. */
static Patch scratch;
static void generate_mixed(Patch *p, unsigned recipe, uint32_t seed, unsigned circuit, uint32_t circuit_seed_)
{
    generate(p, recipe, seed);
    generate(&scratch, circuit, circuit_seed_);
    for (unsigned i = DRONE_STRIPS / 2; i < DRONE_STRIPS; ++i) p->voice[i] = scratch.voice[i];
    p->path = DRONE_PATH_MIXED;
    p->split = DRONE_STRIPS / 2;
    p->route_a = DRONE_STRIPS / 2;
    if (p->route_b == p->route_a) p->route_b = 1;
    p->circuit = (uint8_t)circuit;
    p->circuit_makeup = recipes[circuit].makeup;
    p->squeeze = scratch.squeeze;
    p->link_k = scratch.link_k;
}

static unsigned draw_circuit(unsigned last, uint32_t seed)
{
    rng = seed ? seed : 0x7f4a7c15u;
    unsigned recipe;
    do recipe = (unsigned)between(1, RECIPES - 1);
    while (recipe == last || recipes[recipe].path != DRONE_PATH_MIXED || !(recipes[recipe].flags & ON_RIGHT));
    return recipe;
}

static void load_initial(void)
{
    if (loaded) return;
    loaded = 1;
    path_seed[0] = 0;
    generate(&pending, 0, 0);
    apply(&pending);
}

/* Metamorphosis: instead of fading out, the playing patch glides into the next one. Every
 * continuous setting moves from where it was to where the new patch has it, two strips per
 * block; delay lengths sliding make tape-speed swoops. Settings that cannot glide
 * (modulation targets, routes, links) change halfway, when the modulation depths, which fade out
 * over the first half, are at zero. Nothing is reset, so the loops keep ringing through it. */
enum { MORPH_ONE = 1 << 14 };
static Patch morph_from;
static int8_t morph_pan[DRONE_STRIPS];
static int8_t morph_depth[DRONE_STRIPS];
static uint16_t morph_gate[DRONE_STRIPS];
static uint8_t morph_touched[DRONE_STRIPS];     /* strips whose knob moved: they keep the user's pan, depth and gate */
static uint8_t morphing, morph_switched;
static uint32_t morph_pos, morph_rate, morph_seed;  /* position Q24 of the whole glide */
static unsigned morph_block;

static const uint8_t morph_i16[] = {
    offsetof(Voice, damping), offsetof(Voice, loop_base), offsetof(Voice, loop_push), offsetof(Voice, cross),
    offsetof(Voice, timbre), offsetof(Voice, ring), offsetof(Voice, noise), offsetof(Voice, osc_level),
    offsetof(Voice, knee), offsetof(Voice, formant_f), offsetof(Voice, formant_q), offsetof(Voice, formant_mix),
    offsetof(Voice, mix_damped), offsetof(Voice, mix_driven), offsetof(Voice, mix_osc), offsetof(Voice, charge_k),
    offsetof(Voice, leak_k), offsetof(Voice, drain_k), offsetof(Voice, start_th), offsetof(Voice, stop_th),
    offsetof(Voice, sag_floor), offsetof(Voice, supply), offsetof(Voice, thump_mix), offsetof(Voice, thump_exc),
    offsetof(Voice, hold_charge_k), offsetof(Voice, hold_drain_k),
};
static const uint8_t morph_u32[] = {
    offsetof(Voice, osc_step), offsetof(Voice, delay_q8), offsetof(Voice, drift_rate), offsetof(Voice, lfo_step),
};

static int32_t glide(int32_t from, int32_t to, int32_t t)
{
    return from + (((to - from) >> 1) * t >> 13);
}

static uint32_t glide_u32(uint32_t from, uint32_t to, int32_t t)
{
    return (uint32_t)((int64_t)from + (((int64_t)to - (int64_t)from) * t >> 14));
}

/* The settings that change in one go, halfway. */
static void morph_switch_voice(Voice *v, const Voice *to)
{
    v->lfo_shape = to->lfo_shape;
    v->mod_count = to->mod_count;
    memcpy(v->mod_target, to->mod_target, sizeof(v->mod_target));
    memcpy(v->mod_weight, to->mod_weight, sizeof(v->mod_weight));
    v->thump_shift = to->thump_shift;
    v->release_shift = to->release_shift;
    v->drift_amount = to->drift_amount;
}

static void morph_advance(unsigned frames)
{
    if (!morphing) return;
    morph_pos += morph_rate * frames;
    const int32_t t = morph_pos >= (1u << 24) ? MORPH_ONE : (int32_t)(morph_pos >> 10);
    const Patch *to = &pending;
    /* Two strips a block keeps the cost small; each moves every 4 ms. */
    for (unsigned k = 0; k < 2; ++k) {
        const unsigned i = (morph_block * 2u + k) & 7u;
        Voice *v = &patch.voice[i];
        const Voice *a = &morph_from.voice[i], *b = &to->voice[i];
        for (unsigned n = 0; n < sizeof(morph_i16); ++n) {
            const unsigned o = morph_i16[n];
            *(int16_t *)((uint8_t *)v + o) = (int16_t)glide(*(const int16_t *)((const uint8_t *)a + o),
                                                           *(const int16_t *)((const uint8_t *)b + o), t);
        }
        for (unsigned n = 0; n < sizeof(morph_u32); ++n) {
            const unsigned o = morph_u32[n];
            *(uint32_t *)((uint8_t *)v + o) = glide_u32(*(const uint32_t *)((const uint8_t *)a + o),
                                                        *(const uint32_t *)((const uint8_t *)b + o), t);
        }
        if (!morph_touched[i]) {
            pan_user[i] = (int8_t)glide(morph_pan[i], b->pan, t);
            gate_user[i] = (uint16_t)clamp(glide(morph_gate[i], b->gate, t), b->gate ? DRONE_GATE_MIN : 0, DRONE_GATE_MAX);
            mod_depth[i] = (int8_t)(t < MORPH_ONE / 2 ? glide(morph_depth[i], 0, 2 * t)
                                                      : glide(0, b->depth0, 2 * (t - MORPH_ONE / 2)));
        }
    }
    ++morph_block;
    patch.makeup = glide(morph_from.makeup, to->makeup, t);
    if (!morph_switched && t >= MORPH_ONE / 2) {
        morph_switched = 1;
        patch.route_a = to->route_a;
        patch.route_b = to->route_b;
        patch.route_b_sign = to->route_b_sign;
        for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
            morph_switch_voice(&patch.voice[i], &to->voice[i]);
            held_user[i] = to->voice[i].held;
            link_user[i] = to->voice[i].link;
        }
    }
    if (t >= MORPH_ONE) {
        /* Arrived: the new patch as drawn, with the panel's own changes kept. */
        morphing = 0;
        patch = *to;
        for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
            if (morph_touched[i]) continue;
            pan_user[i] = to->voice[i].pan;
            gate_user[i] = to->voice[i].gate;
            mod_depth[i] = (int8_t)to->voice[i].depth0;
        }
        path_recipe[patch.path] = patch.recipe;
        path_seed[patch.path] = morph_seed;
        path_key[patch.path] = patch.key;
    }
}

/* The whole patch of a path changes: a cut (fade out, then in). recipe is the drones'. */
static void draw(unsigned path, unsigned recipe, uint32_t seed)
{
    morphing = 0;
    half_leaving = half_coming = 0;
    half_gain[0] = half_gain[1] = MASTER_ONE;
    if (path == DRONE_PATH_MIXED) generate_mixed(&pending, recipe, seed, circuit_recipe, circuit_seed);
    else generate(&pending, recipe, seed);
    path_recipe[path] = (uint8_t)recipe;
    path_seed[path] = seed;
    path_key[path] = 0;
    key_settle(true);
    restoring = 0;
    fade = FADE_OUT;
}

static const Patch *current(void)
{
    return fade == FADE_OUT ? &pending : &patch;
}

/* In the mixed path, outside a cut: only one half changes, under its own fade. */
static void draw_half(unsigned half, unsigned recipe, uint32_t seed)
{
    morphing = 0;
    if (half == HALF_DRONES) {
        path_recipe[DRONE_PATH_MIXED] = (uint8_t)recipe;
        path_seed[DRONE_PATH_MIXED] = seed;
        path_key[DRONE_PATH_MIXED] = 0;
        key_settle(true);
    }
    generate_mixed(&pending, path_recipe[DRONE_PATH_MIXED], path_seed[DRONE_PATH_MIXED], circuit_recipe, circuit_seed);
    half_leaving |= (uint8_t)half;
    half_coming &= (uint8_t)~half;
}

unsigned drone_synth_new_patch_from(unsigned recipe, uint32_t seed)
{
    load_initial();
    if (recipe >= RECIPES) recipe = RECIPES - 1;
    const unsigned path = current()->path;
    if (recipes[recipe].path == DRONE_PATH_MIXED) {
        /* a circuit recipe: into the mixed path, or a new circuit half there */
        circuit_recipe = (uint8_t)recipe;
        circuit_seed = seed;
        if (path == DRONE_PATH_MIXED && fade != FADE_OUT) {
            draw_half(HALF_CIRCUITS, recipe, seed);
        } else {
            const unsigned drones = path_recipe[DRONE_PATH_MIXED] < RECIPES ? path_recipe[DRONE_PATH_MIXED] : current()->recipe;
            draw(DRONE_PATH_MIXED, drones, path_recipe[DRONE_PATH_MIXED] < RECIPES ? path_seed[DRONE_PATH_MIXED] : seed ^ 0x5bd1e995u);
        }
    } else if (path == DRONE_PATH_MIXED && fade != FADE_OUT) {
        draw_half(HALF_DRONES, recipe, seed);
    } else {
        draw(path, recipe, seed);
    }
    return recipe;
}

static unsigned draw_drone(unsigned last, uint32_t seed)
{
    rng = seed ? seed : 0x2545f491u;
    /* Never the same recipe twice in a row; origin and the by-name recipes come back only by name. */
    unsigned recipe;
    do recipe = (unsigned)between(1, RECIPES - 1);
    while (recipe == last || recipes[recipe].path != DRONE_PATH_DRONE || !(recipes[recipe].flags & ON_RIGHT));
    return recipe;
}

unsigned drone_synth_new_patch(uint32_t seed)
{
    load_initial();
    const unsigned recipe = draw_drone(current()->recipe, seed);
    return drone_synth_new_patch_from(recipe, random32());
}

unsigned drone_synth_new_circuit(uint32_t seed)
{
    load_initial();
    if (current()->path != DRONE_PATH_MIXED) return circuit_recipe;
    const unsigned recipe = draw_circuit(current()->circuit, seed);
    return drone_synth_new_patch_from(recipe, random32());
}

unsigned drone_synth_circuit(void)
{
    load_initial();
    return current()->path == DRONE_PATH_MIXED ? current()->circuit : 0xffu;
}

unsigned drone_synth_morph(uint32_t seed, unsigned ms)
{
    load_initial();
    /* During a cut the old patch is already leaving: a morph would start from silence. The mixed
     * path does not morph (holding Right draws new circuits there). */
    if (fade == FADE_OUT || patch.path != DRONE_PATH_DRONE) return current()->recipe;
    /* A morph from the middle of another starts from wherever that glide has got to. */
    const unsigned path = patch.path, last = patch.recipe;
    morphing = 0;
    rng = seed ? seed : 0x2545f491u;
    unsigned recipe;
    (void)path;
    recipe = draw_drone(last, seed);
    morph_seed = random32();
    key_settle(false);
    generate(&pending, recipe, morph_seed);
    restoring = 0;
    morph_from = patch;
    /* The panel and the console name the patch it is heading for. */
    patch.recipe = (uint8_t)recipe;
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        morph_pan[i] = pan_user[i];
        morph_depth[i] = mod_depth[i];
        morph_gate[i] = gate_user[i];
        morph_touched[i] = 0;
    }
    morph_switched = 0;
    morph_pos = 0;
    morph_rate = (1u << 24) / ((ms ? ms : 1) * (DRONE_SAMPLE_RATE / 1000u));
    morph_block = 0;
    morphing = 1;
    return recipe;
}

int drone_synth_morphing(void)
{
    return morphing;
}

unsigned drone_synth_switch_path(uint32_t seed)
{
    load_initial();
    const unsigned path = current()->path ^ 1u;
    /* Back to what that path played last, drawn again from the same seed. */
    if (path_recipe[path] < RECIPES && (path == DRONE_PATH_DRONE || circuit_recipe < RECIPES)) {
        const uint8_t key = path_key[path];
        draw(path, path_recipe[path], path_seed[path]);
        set_key_now(&pending, key);
        path_key[path] = key;
        return path_recipe[path];
    }
    /* The first time in the mixed path: new drones and new circuits. The playing patch keeps its
     * own path until the fade-out ends and the new one replaces it. */
    rng = seed ? seed : 0x2545f491u;
    const uint32_t drone_seed = random32(), circuit_draw = random32();
    const unsigned recipe = draw_drone(0xff, drone_seed);
    const uint32_t recipe_seed = random32();
    circuit_recipe = (uint8_t)draw_circuit(0xff, circuit_draw);
    circuit_seed = random32();
    draw(path, recipe, recipe_seed);
    return recipe;
}

unsigned drone_synth_path(void)
{
    load_initial();
    return current()->path;
}

unsigned drone_synth_recipe(void)
{
    load_initial();
    return current()->recipe;
}

unsigned drone_synth_recipe_path(unsigned recipe)
{
    return recipe < RECIPES ? recipes[recipe].path : 0;
}

void drone_synth_set_link(unsigned strip, int on)
{
    if (strip < DRONE_STRIPS) link_user[strip] = on != 0;
}

int drone_synth_link(unsigned strip)
{
    load_initial();
    return strip < DRONE_STRIPS ? link_user[strip] : 0;
}

void drone_synth_set_held(unsigned strip, int on)
{
    if (strip < DRONE_STRIPS) held_user[strip] = on != 0;
}

int drone_synth_held(unsigned strip)
{
    load_initial();
    return strip < DRONE_STRIPS ? held_user[strip] : 0;
}

void drone_synth_set_gate(unsigned strip, int gate)
{
    if (strip >= DRONE_STRIPS) return;
    gate_user[strip] = (uint16_t)clamp(gate, DRONE_GATE_MIN, DRONE_GATE_MAX);
    morph_touched[strip] = 1;
}

int drone_synth_gate(unsigned strip)
{
    load_initial();
    return strip < DRONE_STRIPS ? gate_user[strip] : 0;
}

uint32_t drone_synth_starts(unsigned strip)
{
    return strip < DRONE_STRIPS ? strips[strip].starts : 0;
}

void drone_synth_set_key(unsigned key)
{
    load_initial();
    if (key > 6) key = 6;
    if (fade == FADE_OUT) {
        set_key_now(&pending, key);
        path_key[pending.path] = pending.key;
        return;
    }
    if (!patch.tonal && !(morphing && pending.tonal)) return;
    if (morphing) {
        /* Both ends of the glide move, so it carries on in the new key. */
        set_key_now(&morph_from, key);
        set_key_now(&pending, key);
        patch.key = (uint8_t)key;
        return;
    }
    patch.key = (uint8_t)key;
    path_key[patch.path] = (uint8_t)key;
    key_values(&patch, key, key_step, key_delay);
    /* A random order, one slot each across the spread, a little jitter inside the slot. */
    uint8_t order[DRONE_STRIPS];
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) order[i] = (uint8_t)i;
    for (unsigned i = DRONE_STRIPS - 1; i > 0; --i) {
        key_random ^= key_random << 13;
        key_random ^= key_random >> 17;
        key_random ^= key_random << 5;
        const unsigned j = key_random % (i + 1), t = order[i];
        order[i] = order[j];
        order[j] = (uint8_t)t;
    }
    if (!key_gliding)
        for (unsigned i = 0; i < DRONE_STRIPS; ++i) key_amp[i] = MASTER_ONE;
    for (unsigned slot = 0; slot < DRONE_STRIPS; ++slot) {
        const unsigned i = order[slot];
        /* the mixed path's circuits have no key */
        if (i >= patch.split) continue;
        /* Waiting or on the way down, a strip simply lands on the newest key. */
        if (key_phase[i] == KEY_WAIT || key_phase[i] == KEY_FALL) continue;
        key_phase[i] = KEY_WAIT;
        key_wait[i] = (uint16_t)(slot * KEY_SPREAD_MS / DRONE_STRIPS + (key_random >> (slot * 3)) % (KEY_SPREAD_MS / DRONE_STRIPS / 2));
    }
    key_gliding = 1;
}

int drone_synth_key(void)
{
    load_initial();
    const Patch *p = morphing ? &pending : current();
    return p->tonal ? p->key : -1;
}

void drone_synth_describe_key(char *out, unsigned size)
{
    load_initial();
    if (!size) return;
    const Patch *p = morphing ? &pending : current();
    if (!p->tonal) {
        out[0] = '\0';
        return;
    }
    snprintf(out, size, "%s %s, key %u (%s)", note_names[p->root], scales[p->scale].name, p->key + 1u,
             note_names[(p->root + degree_semitones(p->scale, p->key)) % 12u]);
}

void drone_synth_release(int on)
{
    releasing = on != 0;
}

int drone_synth_released(void)
{
    return releasing && release_gain == 0;
}


unsigned drone_synth_recipe_count(void)
{
    return RECIPES;
}

const char *drone_synth_recipe_name(unsigned recipe)
{
    return recipe < RECIPES ? recipes[recipe].name : "?";
}

void drone_synth_set_pan(unsigned strip, int pan)
{
    if (strip >= DRONE_STRIPS) return;
    pan_user[strip] = (int8_t)clamp(pan, DRONE_PAN_MIN, DRONE_PAN_MAX);
    morph_touched[strip] = 1;
}

int drone_synth_pan(unsigned strip)
{
    load_initial();
    return strip < DRONE_STRIPS ? pan_user[strip] : 0;
}

void drone_synth_set_mod_depth(unsigned strip, int depth)
{
    if (strip >= DRONE_STRIPS) return;
    mod_depth[strip] = (int8_t)clamp(depth, DRONE_MOD_MIN, DRONE_MOD_MAX);
    morph_touched[strip] = 1;
}

int drone_synth_mod_depth(unsigned strip)
{
    return strip < DRONE_STRIPS ? mod_depth[strip] : 0;
}

void drone_synth_reroll_mod(unsigned strip, uint32_t seed)
{
    load_initial();
    if (strip >= DRONE_STRIPS) return;
    rng = seed ? seed : 0x2545f491u;
    for (unsigned i = 0; i < 4; ++i) random32();
    draw_mod(&patch.voice[strip]);
}

void drone_synth_describe_circuit(unsigned strip, char *out, unsigned size)
{
    load_initial();
    if (!size) return;
    out[0] = '\0';
    if (strip >= DRONE_STRIPS) return;
    const Voice *v = &patch.voice[strip];
    const Strip *t = &strips[strip];
    snprintf(out, size, "every=%ums hears=%d absorb=%d trip=%d sparks=%u set-off=%u trips=%u", v->spark_ms,
             v->sympathy, v->absorb, v->trip_th, (unsigned)t->sparks, (unsigned)t->sets_off, (unsigned)t->trips);
}

void drone_synth_describe_mod(unsigned strip, char *out, unsigned size)
{
    load_initial();
    if (!size) return;
    out[0] = '\0';
    if (strip >= DRONE_STRIPS) return;
    const Voice *v = &patch.voice[strip];
    unsigned used = 0;
    for (unsigned n = 0; n < v->mod_count; ++n) {
        const char *name = target_names[v->mod_target[n]];
        const unsigned length = (unsigned)strlen(name);
        if (used + length + 3 > size) break;
        if (n) out[used++] = v->mod_weight[n] < 0 ? '-' : '+';
        else if (v->mod_weight[n] < 0) out[used++] = '-';
        memcpy(out + used, name, length);
        used += length;
        out[used] = '\0';
    }
}

unsigned drone_synth_save(void *out, unsigned size)
{
    load_initial();
    /* Mid fade-out the panel still shows the old patch; a long press never lands there. */
    if (size < sizeof(SessionRecord) || fade == FADE_OUT || morphing) return 0;
    SessionRecord *r = (SessionRecord *)out;
    memset(r, 0, sizeof(*r));
    r->magic = SESSION_MAGIC;
    r->version = SESSION_VERSION;
    r->recipe = patch.recipe;
    r->seed = path_seed[patch.path];
    r->other_recipe = path_recipe[patch.path ^ 1u];
    r->other_seed = path_seed[patch.path ^ 1u];
    r->key = patch.key;
    r->path = patch.path;
    r->circuit = circuit_recipe;
    r->circuit_seed = circuit_seed;
    r->other_key = path_key[patch.path ^ 1u];
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        const Voice *v = &patch.voice[i];
        SessionStrip *t = &r->strip[i];
        t->pan = pan_user[i];
        t->depth = mod_depth[i];
        t->held = held_user[i];
        t->link = link_user[i];
        t->gate = gate_user[i];
        t->lfo_shape = v->lfo_shape;
        t->mod_count = v->mod_count;
        t->lfo_step = v->lfo_step;
        memcpy(t->mod_target, v->mod_target, sizeof(t->mod_target));
        memcpy(t->mod_weight, v->mod_weight, sizeof(t->mod_weight));
    }
    return sizeof(SessionRecord);
}

/* Version 1 numbered the wild drones 23..29, after the rhythm recipes (12..22, gone). */
static unsigned v1_recipe(unsigned recipe)
{
    return recipe < 12 ? recipe : recipe >= 23 && recipe < 30 ? recipe - 11 : 0xffu;
}

/* The record's path and drone recipe as this firmware numbers them; 0xff: not readable. */
static unsigned session_recipe(const SessionRecord *r, unsigned length)
{
    if (r->magic != SESSION_MAGIC) return 0xffu;
    if (r->version == 1 && length >= SESSION_V1_BYTES) return v1_recipe(r->recipe);
    if (r->version != SESSION_VERSION || length < sizeof(SessionRecord) || r->recipe >= RECIPES ||
        recipes[r->recipe].path != DRONE_PATH_DRONE || r->path > DRONE_PATH_MIXED)
        return 0xffu;
    if (r->path == DRONE_PATH_MIXED && (r->circuit >= RECIPES || recipes[r->circuit].path != DRONE_PATH_MIXED)) return 0xffu;
    return r->recipe;
}

int drone_synth_session_valid(const void *data, unsigned length)
{
    const SessionRecord *r = (const SessionRecord *)data;
    if (length < SESSION_V1_BYTES || session_recipe(r, length) >= RECIPES) return 0;
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        const SessionStrip *t = &r->strip[i];
        if (t->mod_count > DRONE_MOD_SLOTS) return 0;
        for (unsigned n = 0; n < t->mod_count; ++n)
            if (t->mod_target[n] >= T_COUNT) return 0;
    }
    return 1;
}

unsigned drone_synth_session_path(const void *data)
{
    const SessionRecord *r = (const SessionRecord *)data;
    return r->version == SESSION_VERSION ? r->path : DRONE_PATH_DRONE;
}

int drone_synth_load(const void *data, unsigned length)
{
    load_initial();
    if (!drone_synth_session_valid(data, length)) return 0;
    const SessionRecord *r = (const SessionRecord *)data;
    const unsigned path = drone_synth_session_path(data), recipe = session_recipe(r, length);
    if (r->version == SESSION_VERSION && r->circuit < RECIPES && recipes[r->circuit].path == DRONE_PATH_MIXED) {
        circuit_recipe = r->circuit;
        circuit_seed = r->circuit_seed;
    }
    draw(path, recipe, r->seed);
    set_key_now(&pending, r->key < 7 ? r->key : 0);
    path_key[pending.path] = pending.key;
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &pending.voice[i];
        const SessionStrip *t = &r->strip[i];
        v->lfo_shape = t->lfo_shape ? 1 : 0;
        v->mod_count = t->mod_count;
        v->lfo_step = t->lfo_step;
        memcpy(v->mod_target, t->mod_target, sizeof(v->mod_target));
        memcpy(v->mod_weight, t->mod_weight, sizeof(v->mod_weight));
    }
    const unsigned other = pending.path ^ 1u;
    const unsigned other_recipe = r->version == 1 ? v1_recipe(r->other_recipe) : r->other_recipe;
    if (other_recipe < RECIPES && recipes[other_recipe].path == DRONE_PATH_DRONE &&
        (other == DRONE_PATH_DRONE || circuit_recipe < RECIPES)) {
        path_recipe[other] = (uint8_t)other_recipe;
        path_seed[other] = r->other_seed;
        path_key[other] = r->other_key < 7 ? r->other_key : 0;
    } else {
        path_recipe[other] = 0xff;
    }
    restore = *r;
    restoring = 1;
    return 1;
}

void drone_synth_fader(unsigned strip, uint16_t position)
{
    if (strip >= DRONE_STRIPS) return;
    if (position > 1023) position = 1023;
    strips[strip].target_q20 = (int32_t)position << 10;
}

/* ------------------------------------------------------------------ rendering */

/* Modulation and slow drift move once per block (1 ms); only the network runs at audio rate. */
static void update_controls(unsigned frames)
{
    _Pragma("clang loop unroll(disable)")
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Strip *s = &strips[i];
        const Voice *v = &patch.voice[i];
        Control *c = &control[i];

        const int32_t drift = sine(s->drift + (i << 28));
        s->drift += frames * v->drift_rate;
        int64_t step = (int64_t)v->osc_step + (int64_t)drift * v->drift_amount;
        int64_t delay = v->delay_q8;
        int32_t damping = v->damping, loop_base = v->loop_base, cross = v->cross;
        int32_t timbre = v->timbre, ring = v->ring, noise = v->noise, pan = pan_user[i];
        int32_t formant = v->formant_f, amp = 32767;

        const uint32_t before = s->lfo_phase;
        s->lfo_phase += frames * v->lfo_step;
        int32_t lfo;
        if (v->lfo_shape == 0) {
            lfo = sine(s->lfo_phase);
        } else {
            if (s->lfo_phase < before) {
                lfo_random ^= lfo_random << 13;
                lfo_random ^= lfo_random >> 17;
                lfo_random ^= lfo_random << 5;
                s->random_from = s->random_to;
                s->random_to = (int16_t)(lfo_random >> 16);
            }
            lfo = s->random_from + (int32_t)(((int64_t)(s->random_to - s->random_from) * (s->lfo_phase >> 16)) >> 16);
        }
        const int32_t depth = mod_depth[i];
        const int32_t m = lfo * depth / DRONE_MOD_MAX;
        for (unsigned n = 0; depth && n < v->mod_count; ++n) {
            const int32_t a = m * v->mod_weight[n] / 127;
            switch (v->mod_target[n]) {
            case T_PITCH:    step += (step * a) >> 17; break;
            case T_DELAY:    delay += (delay * a) >> 16; break;
            case T_DAMP:     damping += a / 10; break;
            case T_FEEDBACK: loop_base += a / 5; break;
            case T_CROSS:    cross += a >> 8; break;
            case T_TIMBRE:   timbre += a >> 7; break;
            case T_RING:     ring += a >> 1; break;
            case T_NOISE:    noise += a >> 3; break;
            case T_PAN:      pan += a >> 9; break;
            case T_FORMANT:  formant += (formant * a) >> 16; break;
            case T_AMP: {
                const int32_t weight = v->mod_weight[n] < 0 ? -v->mod_weight[n] : v->mod_weight[n];
                /* Tremolo only takes level away; a negative depth turns its LFO upside down. */
                const int32_t unipolar = (((depth < 0 ? -lfo : lfo) + 32768) >> 1) * (depth < 0 ? -depth : depth) / DRONE_MOD_MAX;
                amp -= unipolar * weight / 127;
                break;
            }
            }
        }
        c->step = (uint32_t)step;
        c->delay_q8 = (uint32_t)clamp((int32_t)delay, MIN_DELAY << 8, MAX_DELAY << 8);
        c->damping = clamp(damping, 150, 4000);
        c->loop_base = clamp(loop_base, 8000, 30000);
        c->loop_push = v->loop_push;
        c->cross = clamp(cross, 0, 255);
        c->timbre = clamp(timbre, 0, 255);
        c->ring = clamp(ring, 0, 32767);
        c->noise = clamp(noise, 0, 6000);
        c->formant_f = clamp(formant, 600, 16000);
        if (key_gliding) amp = (amp * key_amp[i]) >> 15;
        c->amp = clamp(amp, 0, 32767);
        /* Constant-power pan: a quarter sine cycle from left to right. */
        const uint32_t angle = (uint32_t)(clamp(pan, DRONE_PAN_MIN, DRONE_PAN_MAX) + 64) << 23;
        c->gl = sine(angle + (1u << 30));
        c->gr = sine(angle);
    }
    /* Circuits: a discharge lasts the gate's milliseconds. Its own discharges come twice as
     * often with the fader up as with it down near the bottom. */
    _Pragma("clang loop unroll(disable)")
    for (unsigned i = patch.split; i < DRONE_STRIPS; ++i) {
        Control *c = &control[i];
        const int32_t level = strips[i].level_q20 >> 5;
        c->gate_samples = (int32_t)gate_user[i] * (DRONE_SAMPLE_RATE / 1000);
        c->spark_mean = (((int32_t)patch.voice[i].spark_ms * (DRONE_SAMPLE_RATE / 1000) >> 2) * (65536 - ((level * 3) >> 1))) >> 13;
    }
}

static void advance_fade(void)
{
    if (fade == FADE_OUT) {
        master -= FADE_OUT_STEP;
        if (master <= 0) {
            master = 0;
            apply(&pending);
            fade = FADE_IN;
        }
    } else if (fade == FADE_IN) {
        master += FADE_IN_STEP;
        if (master >= MASTER_ONE) {
            master = MASTER_ONE;
            fade = FADE_STEADY;
        }
    }
}

HOT int32_t magnitude(int32_t x)
{
    return x < 0 ? -x : x;
}

/* One drone strip for one sample: the oscillator, the loop it excites and what it sends. Both
 * sample loops use it; forced inline, it costs no call. */
HOT void drone_voice(unsigned i, const int16_t *previous, int16_t *next, unsigned route_a, unsigned route_b,
                     int32_t sign_b, int32_t *left, int32_t *right)
{
    Strip *s = &strips[i];
    const Voice *v = &patch.voice[i];
    const Control *c = &control[i];
    s->level_q20 += (s->target_q20 - s->level_q20) >> 8;
    const int32_t level = s->level_q20 >> 5;
    const int32_t pressure = (level * level) >> 15;
    /* Every voice sees the same previous sample, independent of render order. */
    const int32_t cross = previous[(i + route_a) & 7u] + ((previous[(i + route_b) & 7u] * sign_b) >> 1);
    const int32_t receive = 768 + (pressure >> 3);
    const int32_t modulation = (cross * receive) >> 12;
    const uint32_t excursion = (uint32_t)(modulation * c->cross) << 12;
    /* Feedback FM from the average of the last two outputs, which keeps it from hunting. */
    const uint32_t self = (uint32_t)((s->osc1 + s->osc2) * c->timbre) << 7;

    s->phase += c->step;
    const int32_t oscillator = sine(s->phase + excursion + self);
    s->osc2 = s->osc1;
    s->osc1 = oscillator;
    const int32_t noise = ((((int32_t)((noise_state >> (i * 3u)) & 255u)) - 128) * c->noise) >> 7;

    const uint32_t whole = c->delay_q8 >> 8;
    const int32_t fraction = (int32_t)(c->delay_q8 & 255u);
    const int32_t near = s->delay[(head - whole) & LINE_MASK];
    const int32_t far = s->delay[(head - whole - 1u) & LINE_MASK];
    const int32_t tap = near + (((far - near) * fraction) >> 8);
    /* DC rejection keeps positive feedback from locking to a constant voltage. */
    s->dc += tap - (s->dc >> 8);
    const int32_t ac = tap - (s->dc >> 8);
    s->damped += ((ac - s->damped) * c->damping) >> 12;
    const int32_t loop_gain = c->loop_base + ((pressure * c->loop_push) >> 15);
    const int32_t loop = (s->damped * loop_gain) >> 15;
    const int32_t ring = (((oscillator * modulation) >> 15) * c->ring) >> 15;
    const int32_t excitation = ((oscillator * v->osc_level) >> 15) + (cross >> 1) + ring + noise;
    const int32_t driven = limit(loop + excitation, v->knee, 20000);
    s->delay[head] = (int16_t)driven;

    int32_t voice = (s->damped * v->mix_damped + driven * v->mix_driven + oscillator * v->mix_osc) >> 15;
    if (v->formant_mix) {
        /* Chamberlin state-variable filter at a quarter of the level, so a sharp
         * resonance has room; the band-pass times its damping is unity at the peak. */
        s->lp = clamp(s->lp + ((c->formant_f * s->bp) >> 15), -65000, 65000);
        const int32_t high = (voice >> 2) - s->lp - ((v->formant_q * s->bp) >> 15);
        s->bp = clamp(s->bp + ((c->formant_f * high) >> 15), -65000, 65000);
        const int32_t band = clamp((s->bp * v->formant_q) >> 13, -32767, 32767);
        voice += ((band - voice) * v->formant_mix) >> 15;
    }
    voice = clamp(voice, -32767, 32767);
    next[i] = (int16_t)((voice * pressure) >> 15);
    const int32_t output = (((voice * level) >> 15) * c->amp) >> 15;
    *left += (output * c->gl) >> 15;
    *right += (output * c->gr) >> 15;
}

/* A circuit strip discharges on its own: mostly soon, now and then after a long while, never at
 * a steady rate, so no two gaps match and there is nothing to count along to. */
__attribute__((noinline)) static void spark(Strip *s, const Control *c)
{
    pattern_random ^= pattern_random << 13;
    pattern_random ^= pattern_random >> 17;
    pattern_random ^= pattern_random << 5;
    const uint32_t r = pattern_random;
    const int32_t u = (int32_t)((r >> 8) & 255u);
    const int32_t f = ((u * u) >> 3) + 205;            /* Q12, 0.05 .. 2 times the mean */
    s->spark_wait = ((c->spark_mean >> 2) * f) >> 10;
    if (s->spark_wait < 24) s->spark_wait = 24;
    s->gate_left = (c->gate_samples * (int32_t)(128u + ((r >> 16) & 255u))) >> 8;
    ++s->sparks;
}

/* An overloaded loop cuts out for 1 to 12 ms. */
__attribute__((noinline)) static int16_t trip_length(Strip *s)
{
    pattern_random ^= pattern_random << 13;
    pattern_random ^= pattern_random >> 17;
    pattern_random ^= pattern_random << 5;
    ++s->trips;
    return (int16_t)(24 + (pattern_random >> 24));
}

/* The mixed path: drones on strips 1-4 as in the drone path, circuits on 5-8. */

RAM_LOOP static void render_mixed(int16_t *interleaved, unsigned frames)
{
    const unsigned route_a = patch.route_a, route_b = patch.route_b, split = patch.split;
    const int32_t sign_b = patch.route_b_sign, link_k = patch.link_k;
    /* Passive mixing: the louder the circuits' bus, the less each circuit gets through. */
    const int32_t squeeze = patch.squeeze > 0 ? patch.squeeze : 1;
    bus_gain = (int32_t)(((int64_t)squeeze << 15) / (squeeze + (bus_env > 0 ? bus_env : 0)));
    /* Output gains for the block: each half's makeup, its own fade, the circuits' competition. */
    const int32_t drone_gain = (((patch.makeup * release_gain) >> 15) * half_gain[0]) >> 15;
    const int32_t circuit_gain =
        (((((patch.circuit_makeup * bus_gain) >> 15) * release_gain) >> 15) * half_gain[1]) >> 15;
    /* Circuit fader moves glide over about 85 ms, so a small move shifts the supply smoothly; the
     * glide advances once per block. */
    int32_t fader[DRONE_STRIPS];
    _Pragma("clang loop unroll(disable)")
    for (unsigned i = split; i < DRONE_STRIPS; ++i) {
        Strip *s = &strips[i];
        s->level_q20 += (int32_t)(((int64_t)(s->target_q20 - s->level_q20) * (int32_t)frames) >> 11);
        fader[i] = s->level_q20 >> 5;
    }

    for (unsigned sample = 0; sample < frames; ++sample) {
        noise_state ^= noise_state << 13;
        noise_state ^= noise_state >> 17;
        noise_state ^= noise_state << 5;
        const int16_t *previous = sends[send_bank];
        int16_t *next = sends[send_bank ^ 1u];
        int32_t left = 0, right = 0, circuit_left = 0, circuit_right = 0;

        _Pragma("clang loop unroll(disable)")
        for (unsigned i = 0; i < split; ++i) drone_voice(i, previous, next, route_a, route_b, sign_b, &left, &right);

        _Pragma("clang loop unroll(disable)")
        for (unsigned i = split; i < DRONE_STRIPS; ++i) {
            Strip *s = &strips[i];
            const Voice *v = &patch.voice[i];
            const Control *c = &control[i];
            /* It hears the drone opposite at a quarter: a drone's steady sound at full level fed
             * some circuits as much as 8 dB louder than they play alone. */
            const int32_t cross = (previous[(i + route_a) & 7u] >> 2) + ((previous[(i + route_b) & 7u] * sign_b) >> 1);
            const int32_t heard = magnitude(cross);
            s->heard += (heard - s->heard) >> 5;
            s->heard_slow += (s->heard - s->heard_slow) >> 11;
            /* Discharges: its own, at random, or set off by what it hears. */
            if (--s->spark_wait <= 0) spark(s, c);
            if (s->refractory) {
                --s->refractory;
            } else if (v->sympathy && !s->gate_left && s->heard - s->heard_slow > v->sympathy) {
                /* set off by a sudden rise in what it hears, not by a steady sound: a drone
                 * held under it would otherwise set it off at a fixed rate */
                s->gate_left = c->gate_samples;
                s->refractory = (int16_t)clamp((c->gate_samples << 1) + 480 + (int32_t)((noise_state >> 7) & 2047u), 0, 32767);
                ++s->sets_off;
            }
            int32_t charge = s->charge;
            const bool held = held_user[i];
            if (held || s->gate_left > 0) {
                if (s->gate_left > 0) --s->gate_left;
                /* Held, the supply follows the fader one to one over its whole travel, so every
                 * part of it changes the burst rate. */
                const int32_t target = held ? fader[i] : clamp((fader[i] * v->supply) >> 12, 0, 32767);
                charge += ((target - charge) * (held ? v->hold_charge_k : v->charge_k)) >> 15;
            } else {
                charge -= (charge * v->leak_k) >> 15;
            }
            /* What it hears charges it too, as far as its fader lets it: a no-input channel
             * feeding on the others. Slowly: against the leak, ordinary absorption keeps a strip
             * under its start threshold, the feedback recipe's carries it over. */
            charge += (((heard * v->absorb) >> 15) * (fader[i] >> 7)) >> 14;
            if (charge > 32767) charge = 32767;
            /* Each run stops at a threshold of its own, so a strip left running never settles
             * into a steady pulse. */
            if (s->running) {
                if (charge < s->stop_at) s->running = 0;
            } else if (charge > v->start_th) {
                s->running = 1;
                ++s->starts;
                s->stop_at = (int16_t)((v->stop_th * (int32_t)(154u + ((noise_state >> 9) & 255u))) >> 8);
                if (s->stop_at >= v->start_th) s->stop_at = (int16_t)(v->start_th - 256);
            }
            /* A strip with no charge, nothing audible and no gate open is dormant: it sends
             * nothing and is not heard, so it is skipped until a discharge or a link wakes it. */
            if (!charge && !s->env && !s->gate_left && !held) {
                next[i] = 0;
                s->osc1 = s->osc2 = s->surge = 0;
                continue;
            }

            const int32_t env = s->env;
            const int32_t receive = 768 + (((env * env) >> 15) >> 3);
            const int32_t modulation = (cross * receive) >> 12;

            int32_t oscillator = 0;
            if (s->running) {
                /* A starved oscillator runs slower: pitch falls with the charge. */
                const int32_t speed = v->sag_floor + (((32767 - v->sag_floor) * charge) >> 15);
                const uint32_t excursion = (uint32_t)(modulation * c->cross) << 12;
                const uint32_t self = (uint32_t)((s->osc1 + s->osc2) * c->timbre) << 7;
                /* step * speed / 2^15 in two 32-bit products; 64-bit ones are slow on this CPU. */
                s->phase += (c->step >> 15) * (uint32_t)speed + (((c->step & 0x7fffu) * (uint32_t)speed) >> 15);
                oscillator = sine(s->phase + excursion + self);
                charge -= ((magnitude(oscillator) + 4096) * (held ? v->hold_drain_k : v->drain_k)) >> 15;
                if (charge < 0) charge = 0;
            }
            s->osc2 = s->osc1;
            s->osc1 = oscillator;
            s->charge = charge;
            if (charge > s->env) s->env = charge;
            else s->env = s->env > 8 ? s->env - (s->env >> v->release_shift) - 8 : 0;
            /* The charge's own surges, through a high-pass: thumps and clicks. */
            s->surge += (charge - s->surge) >> v->thump_shift;
            const int32_t surge = charge - s->surge;

            const int32_t noise = ((((int32_t)((noise_state >> (i * 3u)) & 255u)) - 128) * c->noise) >> 7;
            const uint32_t whole = c->delay_q8 >> 8;
            const int32_t fraction = (int32_t)(c->delay_q8 & 255u);
            const int32_t near = s->delay[(head - whole) & LINE_MASK];
            const int32_t far = s->delay[(head - whole - 1u) & LINE_MASK];
            const int32_t tap = near + (((far - near) * fraction) >> 8);
            s->dc += tap - (s->dc >> 8);
            const int32_t ac = tap - (s->dc >> 8);
            s->damped += ((ac - s->damped) * c->damping) >> 12;
            const int32_t loop_gain = c->loop_base + ((charge * c->loop_push) >> 15);
            const int32_t loop = (s->damped * loop_gain) >> 15;
            const int32_t ring = (((oscillator * modulation) >> 15) * c->ring) >> 15;
            /* What it hears reaches its loop as far as it is charged: an unpowered circuit only
             * rings faintly in sympathy. */
            const int32_t excitation = ((oscillator * v->osc_level) >> 15) + modulation + ring + noise +
                                       ((surge * v->thump_exc) >> 15);
            int32_t driven = limit(loop + excitation, v->knee, 20000);
            /* Overload: the loop cuts out and builds up again from noise. */
            if (s->trip) {
                --s->trip;
                driven = noise;
            } else if (v->trip_th && magnitude(driven) > v->trip_th) {
                s->trip = trip_length(s);
                s->damped = 0;
                driven = noise;
            }
            s->delay[head] = (int16_t)driven;

            int32_t voice = (s->damped * v->mix_damped + driven * v->mix_driven + oscillator * v->mix_osc +
                             surge * v->thump_mix) >> 15;
            if (s->trip) voice = (voice * 3) >> 4;
            if (v->formant_mix && env) {
                s->lp = clamp(s->lp + ((c->formant_f * s->bp) >> 15), -65000, 65000);
                const int32_t high = (voice >> 2) - s->lp - ((v->formant_q * s->bp) >> 15);
                s->bp = clamp(s->bp + ((c->formant_f * high) >> 15), -65000, 65000);
                const int32_t band = clamp((s->bp * v->formant_q) >> 13, -32767, 32767);
                voice += ((band - voice) * v->formant_mix) >> 15;
            }
            voice = clamp(voice, -32767, 32767);
            next[i] = (int16_t)((voice * env) >> 15);
            const int32_t output = (((voice * env) >> 15) * c->amp) >> 15;
            circuit_left += (output * c->gl) >> 15;
            circuit_right += (output * c->gr) >> 15;
        }

        /* Linked circuits share charge with the one to their right (8 wraps to 5), every fourth
         * sample with four samples' worth of flow. */
        _Pragma("clang loop unroll(disable)")
        for (unsigned i = split; (sample & 3u) == 3u && i < DRONE_STRIPS; ++i) {
            if (!link_user[i]) continue;
            Strip *a = &strips[i], *b = &strips[i + 1u < DRONE_STRIPS ? i + 1u : split];
            const int32_t flow = ((a->charge - b->charge) * link_k) >> 13;
            a->charge -= flow;
            b->charge += flow;
        }

        bus_env += ((magnitude(circuit_left) + magnitude(circuit_right)) - bus_env) >> 7;
        /* a call into flash on every sample costs real time; only during a fade */
        if (fade != FADE_STEADY) advance_fade();
        const int32_t gd = (drone_gain * master) >> 15, gc = (circuit_gain * master) >> 15;
        left = (((left >> 4) * gd) >> 10) + (((circuit_left >> 4) * gc) >> 10);
        right = (((right >> 4) * gd) >> 10) + (((circuit_right >> 4) * gc) >> 10);
        interleaved[2 * sample] = (int16_t)master_shape(left);
        interleaved[2 * sample + 1] = (int16_t)master_shape(right);
        head = (head + 1u) & LINE_MASK;
        send_bank ^= 1u;
    }
}

RAM_LOOP static void render_drone(int16_t *interleaved, unsigned frames)
{
    const unsigned route_a = patch.route_a, route_b = patch.route_b;
    const int32_t sign_b = patch.route_b_sign;
    const int32_t makeup = (patch.makeup * release_gain) >> 15;

    for (unsigned sample = 0; sample < frames; ++sample) {
        noise_state ^= noise_state << 13;
        noise_state ^= noise_state >> 17;
        noise_state ^= noise_state << 5;
        const int16_t *previous = sends[send_bank];
        int16_t *next = sends[send_bank ^ 1u];
        int32_t left = 0, right = 0;

        _Pragma("clang loop unroll(disable)")
        for (unsigned i = 0; i < DRONE_STRIPS; ++i) drone_voice(i, previous, next, route_a, route_b, sign_b, &left, &right);

        /* a call into flash on every sample costs real time; only during a fade */
        if (fade != FADE_STEADY) advance_fade();
        /* Makeup (Q12) and fade in 32-bit products; the sum's lowest 4 bits are dropped first. */
        const int32_t gain = (makeup * master) >> 15;
        left = ((left >> 4) * gain) >> 10;
        right = ((right >> 4) * gain) >> 10;
        interleaved[2 * sample] = (int16_t)master_shape(left);
        interleaved[2 * sample + 1] = (int16_t)master_shape(right);
        head = (head + 1u) & LINE_MASK;
        send_bank ^= 1u;
    }
}

/* ------------------------------------------------------------------ plate reverb */

/* A plate after the one in Mutable Instruments Clouds and Rings (Emilie Gillet, MIT licence),
 * itself in the line of Griesinger's and Dattorro's: four allpasses diffuse the input, then a
 * loop of two branches, each two allpasses, a one-pole lowpass and a delay, feeds itself, the
 * left output taken after one branch and the right after the other. Two slow LFOs move the
 * branch delays by a few samples, which keeps the tail from ringing metallic. Here it runs on
 * integers in one 16 KiB ring at 12 kHz, once every two output frames: at 24 kHz it cost the
 * rhythm path its last few percent of real time. The delays, half of Clouds' in samples, come out
 * about a third longer than Clouds' in time (a big, soft plate); the tail is band-limited to
 * 6 kHz and joined up linearly between its samples. */
enum { VERB_SIZE = 8192, VERB_MASK = VERB_SIZE - 1 };
enum {
    AP1 = 56, AP2 = 81, AP3 = 120, AP4 = 199, DAP1A = 826, DAP1B = 1019, DEL1 = 1705, DAP2A = 956, DAP2B = 831,
    DEL2 = 2389,
    B_AP1 = 0, B_AP2 = B_AP1 + AP1 + 1, B_AP3 = B_AP2 + AP2 + 1, B_AP4 = B_AP3 + AP3 + 1,
    B_DAP1A = B_AP4 + AP4 + 1, B_DAP1B = B_DAP1A + DAP1A + 1, B_DEL1 = B_DAP1B + DAP1B + 1,
    B_DAP2A = B_DEL1 + DEL1 + 1, B_DAP2B = B_DAP2A + DAP2A + 1, B_DEL2 = B_DAP2B + DAP2B + 1,
    VERB_USED = B_DEL2 + DEL2 + 1,
    VERB_DIFFUSION = 20480,         /* 0.625 */
    VERB_INPUT = 6554,              /* 0.2 of the summed left and right */
};
_Static_assert(VERB_USED <= VERB_SIZE, "the plate's delays must fit its ring");
static int16_t verb[VERB_SIZE];
static uint32_t verb_ptr, verb_lfo1, verb_lfo2;
static int32_t verb_lp1, verb_lp2, verb_last_l, verb_last_r;
/* Q15: wet share of the output, loop gain per branch, lowpass coefficient (higher is brighter). */
static int32_t verb_mix = 8191, verb_time = 22282, verb_tone = 21626;
/* How far the two tank delays sway, in samples (12 kHz): the tail's slow shimmer. */
static int32_t verb_sway2 = 50, verb_sway1 = 20;
static uint8_t verb_pct[DRONE_VERB_PARAMS] = {25, 50, 40, 50};

HOT int16_t verb_sat(int32_t x)
{
    return (int16_t)(x > 32767 ? 32767 : x < -32768 ? -32768 : x);
}

RAM_LOOP static void reverb(int16_t *interleaved, unsigned frames)
{
    /* 0.5 and 0.3 Hz, moved once a block */
    verb_lfo1 += frames * 89478u;
    verb_lfo2 += frames * 53687u;
    int32_t last_l = verb_last_l, last_r = verb_last_r;
    /* The swaying reads stay inside their delays: the wider the sway, the shorter the centre. */
    const int32_t pos2 = ((DEL2 - 10 - verb_sway2) << 8) + ((sine(verb_lfo2) * verb_sway2) >> 7);
    const int32_t pos1 = ((DEL1 - 10 - verb_sway1) << 8) + ((sine(verb_lfo1) * verb_sway1) >> 7);
    const unsigned i2 = (unsigned)pos2 >> 8, i1 = (unsigned)pos1 >> 8;
    const int32_t f2 = pos2 & 255, f1 = pos1 & 255;
    const int32_t kap = VERB_DIFFUSION, krt = verb_time, klp = verb_tone, mix = verb_mix;
    uint32_t ptr = verb_ptr;
    int32_t lp1 = verb_lp1, lp2 = verb_lp2;
#define AT(base, offset) verb[(ptr + (unsigned)(base) + (unsigned)(offset)) & VERB_MASK]
/* Q15 products rounded towards zero: with floor rounding the loop kept a residue of a dozen
 * steps circulating for ever. The loop gain and the lowpass round towards zero, so every pass
 * loses something and the tail dies out; the allpasses, lossless anyway, use plain shifts. */
#define MULZ(x, k) (((x) * (k) + ((x) < 0 ? 32767 : 0)) >> 15)
#define ALLPASS(base, length, k) do { \
        const int32_t tail = AT(base, (length) - 1); \
        acc += (tail * (k)) >> 15; \
        AT(base, 0) = verb_sat(acc); \
        acc = tail - ((acc * (k)) >> 15); \
    } while (0)
    for (unsigned n = 0; n + 1 < frames; n += 2) {
        int16_t *frame = interleaved + 2 * n;
        int32_t acc = (((frame[0] + frame[1] + frame[2] + frame[3]) >> 1) * VERB_INPUT) >> 15;
        ALLPASS(B_AP1, AP1, kap);
        ALLPASS(B_AP2, AP2, kap);
        ALLPASS(B_AP3, AP3, kap);
        ALLPASS(B_AP4, AP4, kap);
        const int32_t diffused = acc;

        int32_t a = AT(B_DEL2, i2), b = AT(B_DEL2, i2 + 1u);
        acc = a + (((b - a) * f2) >> 8);
        acc = diffused + MULZ(acc, krt);
        lp1 += MULZ(acc - lp1, klp);
        acc = lp1;
        ALLPASS(B_DAP1A, DAP1A, -kap);
        ALLPASS(B_DAP1B, DAP1B, kap);
        AT(B_DEL1, 0) = verb_sat(acc);
        const int32_t wet_l = acc * 2;

        a = AT(B_DEL1, i1);
        b = AT(B_DEL1, i1 + 1u);
        acc = a + (((b - a) * f1) >> 8);
        acc = diffused + MULZ(acc, krt);
        lp2 += MULZ(acc - lp2, klp);
        acc = lp2;
        ALLPASS(B_DAP2A, DAP2A, -kap);
        ALLPASS(B_DAP2B, DAP2B, kap);
        AT(B_DEL2, 0) = verb_sat(acc);
        const int32_t wet_r = acc * 2;

        /* the first frame halfway from the last tank sample, the second on this one; the
         * difference is held to 17 bits so a driven input cannot overflow the mix */
        const int32_t mid_l = (last_l + wet_l) >> 1, mid_r = (last_r + wet_r) >> 1;
        frame[0] = (int16_t)limit(frame[0] + ((clamp(mid_l - frame[0], -65535, 65535) * mix) >> 15), 12000, 24000);
        frame[1] = (int16_t)limit(frame[1] + ((clamp(mid_r - frame[1], -65535, 65535) * mix) >> 15), 12000, 24000);
        frame[2] = (int16_t)limit(frame[2] + ((clamp(wet_l - frame[2], -65535, 65535) * mix) >> 15), 12000, 24000);
        frame[3] = (int16_t)limit(frame[3] + ((clamp(wet_r - frame[3], -65535, 65535) * mix) >> 15), 12000, 24000);
        last_l = wet_l;
        last_r = wet_r;
        --ptr;
    }
    verb_last_l = last_l;
    verb_last_r = last_r;
#undef ALLPASS
#undef MULZ
#undef AT
    verb_ptr = ptr;
    verb_lp1 = lp1;
    verb_lp2 = lp2;
}

/* Percentages 0..100. Mix is the wet share. Decay runs the loop gain from 0.4 (about 2 s to
 * -60 dB) to 0.96 (most of a minute). Damping closes the lowpass in the loop, from open (1.0) to
 * dark (0.15), so the tail loses its highs faster. Motion sways the tank delays from still to
 * twice the Clouds amount: more of it is a slow chorus in the tail. */
/* ------------------------------------------------------------------ master filter */

/* A DJ-style filter after the plate: from the centre to the left a low-pass falls from 10 kHz
 * to about 65 Hz, to the right a high-pass rises from 20 Hz to about 6 kHz, both on an
 * exponential sweep. The resonance grows the further it is turned (to a Q of about 1.4). Near the centre it is out
 * of the way: within 3 % it is bypassed, and over the next 10 % it fades in. A trapezoidal
 * state-variable filter (Zavalishin), which stays stable up to the top of the range. */
static int8_t filter_pct;
static int32_t filter_pos;          /* Q8 percent, glided towards filter_pct a block at a time */
static int32_t f_a1, f_a2, f_a3, f_k, f_wet;
static uint8_t f_high, f_active;
static int32_t f_ic1[2], f_ic2[2];

static void filter_coefficients(void)
{
    const int32_t target = (int32_t)filter_pct * 256;
    filter_pos += (target - filter_pos) / 6;
    if (filter_pos - target < 64 && target - filter_pos < 64) filter_pos = target;
    const int32_t pos = filter_pos >> 8, amount = pos < 0 ? -pos : pos;
    if (amount <= 3) {
        if (f_active) f_ic1[0] = f_ic1[1] = f_ic2[0] = f_ic2[1] = 0;
        f_active = 0;
        return;
    }
    f_active = 1;
    f_high = pos > 0;
    const int32_t travel = ((amount - 3) << 12) / 97;            /* Q12, 0..1 */
    f_wet = amount >= 13 ? 32767 : (amount - 3) * 32767 / 10;
    /* cutoff in Hz: low-pass 10 kHz * 2^(-7.25 t), high-pass 20 Hz * 2^(8.25 t) */
    const int32_t hz = f_high ? (20 * exp2_q12((travel * 33) >> 2)) >> 12
                              : (10000 * exp2_q12(-((travel * 29) >> 2))) >> 12;
    /* g = tan(pi fc / fs) from the sine table: a full cycle is 2^32 */
    const uint32_t angle = (uint32_t)(((uint64_t)hz << 31) / DRONE_SAMPLE_RATE);
    const int32_t sn = sine(angle), cs = sine(angle + (1u << 30));
    const int32_t g = cs > 0 ? (int32_t)(((int64_t)sn << 14) / cs) : 16384 * 8;    /* Q14 */
    /* Q13 from here: states reach 17 bits, and two Q13 products of them still fit 32 bits */
    f_k = 9830 - ((travel * 4096) >> 12);                         /* 1.2 down to 0.7 */
    const int64_t denominator = 16384 + (((int64_t)g * (g + (f_k << 1))) >> 14);    /* Q14 */
    f_a1 = (int32_t)(((int64_t)1 << 27) / denominator);          /* Q13 */
    f_a2 = (int32_t)(((int64_t)g * f_a1) >> 14);
    f_a3 = (int32_t)(((int64_t)g * f_a2) >> 14);
}

RAM_LOOP static void dj_filter(int16_t *interleaved, unsigned frames)
{
    filter_coefficients();
    if (!f_active) return;
    const int32_t a1 = f_a1, a2 = f_a2, a3 = f_a3, k = f_k, wet = f_wet;
    for (unsigned n = 0; n < 2 * frames; ++n) {
        const unsigned c = n & 1u;
        const int32_t v0 = interleaved[n];
        const int32_t v3 = v0 - f_ic2[c];
        const int32_t v1 = (a1 * f_ic1[c] + a2 * v3) >> 13;
        const int32_t v2 = f_ic2[c] + ((a2 * f_ic1[c] + a3 * v3) >> 13);
        f_ic1[c] = clamp(2 * v1 - f_ic1[c], -65535, 65535);
        f_ic2[c] = clamp(2 * v2 - f_ic2[c], -65535, 65535);
        const int32_t out = f_high ? v0 - ((k * v1) >> 13) - v2 : v2;
        /* a resonant peak on a driven signal is caught softly, as at the end of the mix */
        interleaved[n] = (int16_t)limit(v0 + ((clamp(out - v0, -65535, 65535) * wet) >> 15), 24000, 32767);
    }
}

void drone_synth_set_volume(int percent)
{
    percent = clamp(percent, 0, 100);
    volume_pct = (uint8_t)percent;
    if (percent <= 50) {
        drive_q8 = 0;
        /* -36 dB at 1 %, +6 dB at 50 %, in Q12 of an octave (6.02 dB) */
        volume_q12 = percent ? exp2_q12((-36 * 50 + 42 * percent) * 4096 / 50 * 100 / 602) : 0;
    } else {
        /* x2 at 50 % up to x16 at 100 % */
        drive_q8 = exp2_q12(4096 + (percent - 50) * 3 * 4096 / 50) >> 4;
    }
}

int drone_synth_volume(void)
{
    return volume_pct;
}

void drone_synth_set_filter(int percent)
{
    filter_pct = (int8_t)clamp(percent, -100, 100);
}

int drone_synth_filter(void)
{
    return filter_pct;
}

void drone_synth_set_reverb(unsigned param, int value)
{
    if (param >= DRONE_VERB_PARAMS) return;
    value = clamp(value, 0, 100);
    if (param == DRONE_VERB_MIX && !verb_mix && value) {
        memset(verb, 0, sizeof(verb));
        verb_lp1 = verb_lp2 = verb_last_l = verb_last_r = 0;
    }
    verb_pct[param] = (uint8_t)value;
    switch (param) {
    case DRONE_VERB_MIX: verb_mix = value * 32767 / 100; break;
    case DRONE_VERB_DECAY: verb_time = 13107 + value * (31457 - 13107) / 100; break;
    case DRONE_VERB_DAMP: verb_tone = 4915 + (100 - value) * (32767 - 4915) / 100; break;
    default:
        verb_sway2 = value;
        verb_sway1 = value * 2 / 5;
        break;
    }
}

int drone_synth_reverb(unsigned param)
{
    return param < DRONE_VERB_PARAMS ? verb_pct[param] : 0;
}

static uint32_t toward(uint32_t from, uint32_t to)
{
    const int64_t d = (int64_t)to - (int64_t)from, near = (to >> 12) + 16;    /* about half a cent */
    if (d > -near && d < near) return to;
    return (uint32_t)((int64_t)from + d / 8);
}

/* Once a block, per strip: wait for its turn, die away, jump at the bottom, swell back while
 * the loop settles (half a cent in about 80 ms). A morph or a cut takes over the pitch: then
 * the strips only swell back, from wherever they were. */
static void glide_key(void)
{
    const bool hold = morphing || fade == FADE_OUT || !patch.tonal;
    bool busy = false;
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        Voice *v = &patch.voice[i];
        if (hold && key_phase[i] != KEY_STEADY) key_phase[i] = KEY_RISE;
        switch (key_phase[i]) {
        case KEY_WAIT:
            if (key_wait[i]) {
                --key_wait[i];
                break;
            }
            key_phase[i] = KEY_FALL;
            /* fall through */
        case KEY_FALL:
            key_amp[i] -= (key_amp[i] >> KEY_FALL_SHIFT) + 1;
            if (key_amp[i] > KEY_FLOOR) break;
            key_amp[i] = KEY_FLOOR;
            v->osc_step = key_step[i];
            key_phase[i] = KEY_RISE;
            break;
        case KEY_RISE:
            key_amp[i] += ((MASTER_ONE - key_amp[i]) >> KEY_RISE_SHIFT) + 1;
            if (key_amp[i] > MASTER_ONE) key_amp[i] = MASTER_ONE;
            if (!hold) v->delay_q8 = toward(v->delay_q8, key_delay[i]);
            if (key_amp[i] == MASTER_ONE && (hold || v->delay_q8 == key_delay[i])) key_phase[i] = KEY_STEADY;
            break;
        }
        busy |= key_phase[i] != KEY_STEADY;
    }
    key_gliding = busy;
}

/* A new patch (under its fade) settles at once; a morph lets the strips swell back. */
static void key_settle(bool now)
{
    for (unsigned i = 0; i < DRONE_STRIPS; ++i) {
        if (now) {
            key_phase[i] = KEY_STEADY;
            key_amp[i] = MASTER_ONE;
        } else if (key_phase[i] != KEY_STEADY) {
            key_phase[i] = KEY_RISE;
        }
    }
    if (now) key_gliding = 0;
}

RAM_LOOP static void dj_filter(int16_t *interleaved, unsigned frames);

void drone_synth_render(int16_t *interleaved, unsigned frames)
{
    load_initial();
    morph_advance(frames);
    if (key_gliding) glide_key();
    if (releasing) {
        release_gain -= (release_gain >> RELEASE_SHIFT) + 1;
        if (release_gain < RELEASE_FLOOR) release_gain = 0;
    } else if (release_gain < MASTER_ONE) {
        /* Back from a pause in about 30 ms. */
        release_gain += ((MASTER_ONE - release_gain) >> 5) + 1;
        if (release_gain > MASTER_ONE) release_gain = MASTER_ONE;
    }
    if (half_leaving | half_coming) {
        for (unsigned h = 0; h < 2; ++h) {
            const uint8_t bit = (uint8_t)(1u << h);
            if (half_leaving & bit) {
                half_gain[h] -= HALF_DOWN;
                if (half_gain[h] <= 0) {
                    half_gain[h] = 0;
                    if (fade != FADE_OUT && patch.path == DRONE_PATH_MIXED) apply_half(&pending, bit);
                    half_leaving &= (uint8_t)~bit;
                    half_coming |= bit;
                }
            } else if (half_coming & bit) {
                half_gain[h] += HALF_UP;
                if (half_gain[h] >= MASTER_ONE) {
                    half_gain[h] = MASTER_ONE;
                    half_coming &= (uint8_t)~bit;
                }
            }
        }
    }
    update_controls(frames);
    if (patch.path == DRONE_PATH_MIXED)
        render_mixed(interleaved, frames);
    else
        render_drone(interleaved, frames);
    /* It keeps ringing through patch changes and after Pause. */
    if (verb_mix) reverb(interleaved, frames);
    dj_filter(interleaved, frames);
}
