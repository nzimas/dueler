<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/logo/dueler-stacked-white.svg">
    <img src="assets/logo/dueler-stacked-black.svg" alt="Dueler" width="300">
  </picture>
</p>

# Dueler

**Dueler is a firmware for the M-VAVE SMC-Mixer that turns it into an instrument of its own: eight drones, or
four drones dwelling with four electroacoustic circuits that set each other off. It makes its own sound, in
stereo, over Bluetooth to a speaker or over USB. No computer needed once it is installed.**

Website, installer and manual: <https://nzimas.github.io/dueler/>

> [!WARNING]
> Unofficial firmware, not made or supported by M-VAVE. It replaces the Mixer's firmware; M-VAVE's is not kept,
> and installing it may void your warranty. You install it at your own risk: see the [disclaimer](#disclaimer).

## What it is

- **Two paths.** The drone path plays eight drone strips. The mixed path keeps drones on strips 1–4 and puts
  circuits on strips 5–8: two kinds of sound in one field, each with its own recipes. Shift + Right switches.
- **Drones.** Each strip is an oscillator exciting a resonant delay loop, fed by its neighbours. The fader sets
  level, loop gain and how much the strip sends to the others, all at once: near the top the loops sing on their
  own. 19 recipes, from just-intonation choirs and bells to rust, swarm, shortwave and tape.
- **Circuits.** No clock and no pattern. Each circuit runs on a store of charge, discharges when it likes, is set
  off by sudden bursts from the others, feeds on what it hears like a no-input mixer, and trips when it overloads.
  After the no-input mixer and the passive circuits of Landscape's Noon, in the spirit of Parmegiani's *De
  Natura Sonorum* and Pierre Henry's *L'Apocalypse de Jean*. Whatever rhythm you hear is coincidental.
- **Metamorphosis.** Hold Right and the drones glide into a new patch over 8 seconds, without silence.
- **A keyboard in the patch's scale.** Seven buttons move the drones through one of 39 scales, voice by voice.
- **Master stage.** A plate reverb, a DJ-style resonant filter, and a volume that drives into warm saturation.
- **Gesture recorder.** Records what your hands do and plays it back in a loop.
- **Sessions.** Eight per path, kept through power-offs and updates.
- **Audio out.** Stereo over Bluetooth, finding a speaker by itself, and stereo over USB at 24 kHz.

## Installing

Open the [installer](https://nzimas.github.io/dueler/install.html) in desktop Chrome, Edge or Opera, plug the
Mixer in with a USB cable that carries data, and follow the steps. From M-VAVE's own firmware it takes a couple
of minutes and one power cycle by hand, with no extra hardware. The same page updates Dueler later; your
settings and sessions stay.

# Manual

## The panel

Each of the eight strips has a knob, four buttons and a fader. The transport row runs Play, Pause, Record,
Rewind, Fast-forward, `<<`, `>>`, Up, Down, Left and Right; Shift and Bluetooth sit beside it.

| Control | What it does |
| --- | --- |
| Play | Starts and stops the sound. Bright while it runs. Pressed while it runs, the sound dies away over about 3 s (Play dim); a press during the tail brings it back at once. Dueler starts stopped. |
| Faders | Each strip's level, loop gain and send to the others, together. All down is silence. |
| Strip top button | The strip's knob pans it. Bright when chosen. |
| Strip second button | The strip's knob sets its modulation depth, −127 through 0 to +127. Below 0 every modulation target moves the other way. |
| Shift + strip second button | Draws new modulation targets for the strip and a new LFO. |
| Right, tap | New drones. In the drone path the whole patch changes; in the mixed path only strips 1–4, while the circuits play on. |
| Right, hold 0.4 s | Drone path: metamorphosis, a glide into a new patch over 8 s (Right blinks fast). Mixed path: new circuits on strips 5–8, while the drones play on. |
| Shift + Right | Switches between the drone path and the mixed path. Each comes back to what it was playing. Right is steady in the drone path and blinks slowly in the mixed path. |
| Rewind … Left (Rewind, Fast-forward, `<<`, `>>`, Up, Down, Left) | A keyboard in the patch's scale: each button plays the drones from one degree of it. |
| Shift + Record … Left | Sessions 1–8 of the path you are in. Shift + hold 0.6 s stores, Shift + tap recalls. |
| Pause | The gesture recorder. |
| Strip third button (strips 5–8, mixed path) | Links the circuit to the one on its right: they share charge. |
| Hold third button + turn the knob (strips 5–8, mixed path) | How long one discharge keeps the circuit's gate open, 1 to 256 ms. |
| Strip bottom button (strips 5–8, mixed path) | Holds the circuit's gate open: it runs on a steady supply and bursts on its own. |
| Shift + knobs 1–4 | The plate reverb: mix, decay, damping, motion. |
| Shift + knob 7 | The DJ filter: left a resonant low-pass, right a resonant high-pass, the middle off. |
| Shift + knob 8 | Master volume. Above halfway it drives the sound into saturation instead of turning it up. |
| Bluetooth, hold 1 s | Switches Bluetooth on and off. A tap does nothing, so a stray hit mid-performance cannot cut the speaker off. |
| Shift + Bluetooth + Play, hold 2 s | Restarts into update mode (for the installer page). |

While you turn a knob, the eight buttons from Record to Left show its value for 1.5 s: a moving dot for pans,
the DJ filter and modulation depth, a bar for the reverb and the volume.

The two lower strip buttons do nothing on drone strips and stay dark.

## The drone path

Each strip is an oscillator exciting a damped delay loop. The fader raises the level, the loop gain and the
send all at once: low, a quiet tone; higher, a resonance; near the top, a loop that sings on its own, held by
soft saturation. Every strip sends to its clockwise neighbour and to the strip four positions away, one of the
two routes inverted. What a strip receives phase-modulates its oscillator and rings through its loop, so the
eight strips play each other.

Each strip's oscillator can modulate itself, from a sine towards a saw, and its voice can pass through a
formant filter. A strip's modulation (its second button and knob) can move pitch, delay, damping, feedback,
cross-modulation, timbre, ring modulation, noise, pan, tremolo and formant, from a slow sine or a gliding random
value.

A new patch fades the old sound out in about 20 ms and builds the new one up from silence. Faders keep their
place: with all of them down, a new patch is silent too. Right never draws the same recipe twice in a row.

| Recipe | Sound |
| --- | --- |
| origin | The first engine: fixed delays, oscillators from 53 to 509 Hz |
| choir | Just-intonation chords on a low root, loops tuned to their notes, vowel formants |
| bells | Plate and bar partials, bright short loops, strong ring modulation |
| beating | One pitch in unison and octaves, spread a few cents: slow beating |
| wind | Noise across short, nearly self-oscillating loops: whistles and breath |
| sub | Roots of 27–45 Hz, gritty oscillators heard directly, dark loops |
| chaos | Unrelated pitches and lengths with strong cross-modulation |
| organ | Harmonic-series stacks on one root, loops tuned to the root |
| edo | Notes from 5, 7, 9, 11, 13, 17, 19 or 22 equal steps per octave |
| glass | High pentatonic partials on bright loops with a little noise |
| two worlds | Two roots a tense interval apart, cross-modulating |
| throat | Rich low tones through sharp formants that pick out harmonics |
| rust | Loops driven into their own saturation: octaves and fifths grinding on a low root |
| swarm | A cloud of close tones a few cents apart, ring-modulating each other: insects |
| shortwave | Hiss through sharp wandering formants, high tones beating: a radio between stations |
| grind | Low roots with self- and cross-modulation near their limits: an industrial growl |
| howl | Loops fed back past singing, held by saturation, their lengths bent slowly |
| bent | Very short loops, maximum cross-modulation, stuttering modulation: circuit-bent bleeps |
| tape | Chords on worn tape: shared wow and flutter, hiss, dull highs |

All recipes are levelled to the same loudness with the faders at 70 %.

### Metamorphosis

Hold Right for 0.4 s in the drone path and the sound glides into a new patch over 8 seconds, without silence.
Right blinks fast meanwhile. A knob turned during the glide keeps that strip's pan or depth. A tap, a path
switch or a session recall ends it.

### Scales and the keyboard

Every patch draws a root, C to B, and a scale, one of 39: the seven modes, harmonic and melodic minor and their
relatives, the ragas todi, marva and purvi, the pentatonics, blues, whole tone, hirajoshi, in-sen, iwato, kumoi,
yo, pelog, prometheus, augmented, diminished and more. In choir, wind, chaos and glass each voice is pulled to
the nearest note of the scale, keeping a little of its own tuning; the other recipes keep their intervals and
move as a block.

The seven buttons from Rewind to Left are a keyboard in that scale: Rewind plays the patch from the root, the
next from the second degree, and so on. Every voice moves by the same number of scale steps, one strip at a
time in a new random order, over about 3 seconds: each dies away, jumps and swells back, like a choir moving to
a new chord voice by voice. The key playing is bright. A new patch starts on the root.

## The mixed path

Shift + Right switches to the mixed path. Strips 1–4 keep playing drones, from the same recipes. Strips 5–8
become circuits: electroacoustic sounds with no clock and no pattern.

Each circuit runs on a store of charge. Its gate opens three ways:

- **On its own**, at random moments: mostly soon after the last discharge, now and then after a long while,
  never at a steady rate. The fader makes them come more often.
- **Set off** by a sudden rise in what it hears, a burst from another strip, so one circuit's burst can set off
  the next. A steady sound does not set it off, however loud.
- **Held**, by the strip's bottom button: it charges and drains continuously, and stalls and restarts at rates
  of its own. Even a held circuit never settles into a pulse.

While the gate is open, the fader sets how much charge flows in. A circuit also feeds on the sound it hears,
the way a no-input mixer's channels do. Its oscillator draws on the charge: the pitch sags as the charge falls,
stalls below one threshold and restarts above a higher one. Surges of charge come out as thumps. A loop pushed
past its limit trips like an overloaded channel: it cuts out for a few milliseconds and builds up again from
noise. Linked circuits (third button) share charge, so a busy one starves its neighbour and a powered one
half-wakes a silent one. The four circuits share one bus: when many sound at once, each gets less through.

The two halves hear each other both ways: each strip receives the strip opposite it (1 hears 5, 5 hears 1, and
so on). A drone's loop is excited by the circuit across from it, and a circuit hears the drone, at a quarter,
so a loud drone colours it without swamping it.

| Circuit recipe | Sound |
| --- | --- |
| sparks | Bright, noisy crackles in short discharges, each circuit quick to set off the next |
| drops | Self-modulated tones through formants that fall as their charge runs out |
| metal | Inharmonic strikes that ring long and set their neighbours ringing in sympathy |
| breath | Noise blown through formants in long, slow-charging gusts |
| motors | Low circuits mostly left running, stalling and restarting at rates of their own |
| feedback | No-input loops at the edge of running away, tripping when they overload |
| earth | Deep thumps and rumbles, big surges, pitch that sinks a long way |
| glass circuit | High glassy pings, cross-modulated, quick to answer each other |

A tap on Right draws new drones, a hold new circuits; each half keeps playing while the other changes. The
keyboard moves the drones only. Metamorphosis is for the drone path.

## Master stage

- **Plate reverb**, after the mix, modelled on the one in Mutable Instruments Clouds and Rings. Shift + knob 1
  sets the mix (0 bypasses it, default 25), 2 the decay (about 2 to 40 s, default 50), 3 the damping (default
  40), 4 the motion, how far its delays sway (default 50). It rings on through patch changes and after a stop.
  Kept across power-offs; not part of sessions.
- **DJ filter**, Shift + knob 7: turned left, a resonant low-pass closes from 10 kHz to about 230 Hz; turned
  right, a resonant high-pass opens from 20 Hz to about 6 kHz. Near the middle it is off and fades in smoothly.
  It starts in the middle at every power-on.
- **Volume**, Shift + knob 8: 43 is about unity, 50 is +6 dB. From 50 to 100 it drives the output into a warm
  saturation, louder and thicker but never past full scale. Kept across power-offs.

## Gesture recorder

Pause records what your hands do and plays it back in a loop:

1. Empty, Pause is dark. A tap starts recording (bright). Faders, pans, depths, gate lengths, links, holds,
   keys and the reverb settings are recorded.
2. A tap closes the loop and plays it at once, over and over. Pause blinks.
3. A tap stops the loop (dim); another plays it again from the start.
4. Holding Pause for 0.6 s empties it.

While the loop plays, the replay moves the sound, not the faders; moving a fader by hand takes that strip back.
The recorder holds about four minutes, and new patches, morphs and path switches do not stop it.

## Sessions

Each path has eight sessions, on Shift + the buttons from Record to Left: Shift + hold 0.6 s stores (the button
flashes), Shift + tap recalls. While Shift is held the buttons show them: dark empty, dim stored, bright the one
last stored or recalled. A session keeps the path, the patch (drones and circuits), redrawn modulation, the
key, pans, depths, links, holds and gate lengths. Faders are not stored: they play the recalled session from
where they are. Sessions survive power-offs and updates.

## Bluetooth audio

Bluetooth is off at every start (dark). Hold the Bluetooth button for a second to switch it on: it blinks while
it searches, connects to the strongest speaker or headphones it hears in pairing mode, or else to the last one
it played to, and stays lit while it plays. A speaker that drops out is reconnected. Hold the button again to
switch it off; the speaker is then free for another device.

To move to another speaker: switch Bluetooth off, put the new speaker in pairing mode (switch the old one off if
it is close by), and switch Bluetooth on.

## USB audio

Over USB the Mixer is a stereo sound input at 24 kHz, named "Dueler": record it straight into a DAW, while
Bluetooth plays too. It also plays into a TRIMUI Brick running [Amalthea](https://nzimas.github.io/amalthea/)
(build 222 or later). It also has a serial console (115200 baud, one command per line; `help` lists them)
for testing and for setting values by number.

# First drone

1. Install Dueler and plug the Mixer into a USB power source or a computer.
2. Pull all eight faders down and press **Play**. It lights up.
3. Push fader 1 up slowly. A tone appears, then a resonance; near the top the loop sings on its own.
4. Bring up faders 2 to 8 to about two thirds. The strips feed each other and the sound thickens and moves.
5. Tap **Right** for new drones. Tap it a few more times: every patch is a new recipe, root and scale.
6. Press **Fast-forward** (the fifth button of the transport row), then **Left**: the drones move
   through the scale, voice by voice.
7. Press a strip's second button and turn its knob: its modulation wakes up. Press the top button again to go
   back to panning.
8. Hold **Right** for half a second: the patch metamorphoses into a new one over 8 seconds.
9. Hold **Shift** and turn knob 1 to bring in more reverb, knob 7 to sweep the DJ filter.
10. Hold **Shift** and press **Right**: the mixed path. Bring up faders 5 to 8 and listen to the circuits wake,
    discharge and set each other off. Hold Right for new circuits.
11. Press a circuit strip's bottom button to keep its gate open, its third button to link it to its neighbour.
12. When you like what plays, hold **Shift** and hold **Record** for 0.6 s: session 1 is stored.
13. Hold the **Bluetooth** button for a second, with a speaker in pairing mode nearby, to play through it.

# Building from source

Dueler is built on [open-smc-mixer](https://github.com/blen2r/open-smc-mixer) (MIT), the open firmware platform
for the SMC-Mixer by Federico Paglioni, blen2r and contributors. This repository holds:

- `firmware/`: Dueler itself, `drone_synth.c` (the sound) and `drone_audio.c` (the panel, sessions, recorder,
  console and outputs).
- `platform/open-smc-mixer.patch`: what Dueler adds to the platform at commit `45ae04f`: USB and Bluetooth audio
  out, the build flags, and the hooks into the mixer application.
- `build-dueler.sh`: clones the platform, applies the patch, adds Dueler, builds and packages the images.
- `docs/`: the website, with the browser installer (`docs/js/mixerinstall.js`, `install.js`) and the images it
  writes in `docs/firmware/`.

You need Docker (with linux/amd64 emulation on Apple silicon) and JieLi's Linux toolchain and post-build tools,
which cannot be redistributed: see the platform's `fw/README.md`, "Building". Then:

```sh
./build-dueler.sh
python3 tools/make_site.py        # after copying the new images to docs/firmware/
node docs/tests/simulate.mjs STOCK-FLASH.bin EXPECTED-FLASH.bin
```

`simulate.mjs` runs the browser installer against a simulated stock Mixer made from a physical flash image, and
compares the result with the flash the platform's `host/install_from_stock.py --board mixer` leaves (the same
steps the page takes, from M-VAVE's firmware to the bootloader).

### How the installer works

The stock firmware has service commands (USB-MIDI SysEx on its "Private" port) that read, erase and write
flash. Over them, the page writes a small installer and the platform's bootloader into free flash, reads every
byte back, and changes one entry in sector 0 so the next start runs the installer. After the power cycle the
installer replaces M-VAVE's firmware with the bootloader, a USB DFU device, and the page writes Dueler over
WebUSB. If anything does not check out before the power cycle, M-VAVE's firmware starts as before. Updates go
straight to the bootloader: the page asks Dueler to restart into it.

# Disclaimer

Dueler is unofficial. It is not made, endorsed or supported by M-VAVE. Installing it replaces the Mixer's
firmware, and M-VAVE's firmware is not kept; it may void your warranty. The installer checks what it writes and
leaves the stock firmware in place until the last moment, but a power loss at the wrong instant, or a Mixer
whose firmware differs from those it was tested with, could leave it unable to start, and recovering it then
needs extra hardware. The software is provided as is, without warranty of any kind; you install and use it at
your own risk.

# Licence

Dueler (`firmware/`) is free software under the GNU General Public License, version 3 only (`LICENSE`). The
platform patch, the build script, the website, the installer and the logo are under the MIT licence
(`LICENSES/MIT.txt`). See [LICENSING.md](LICENSING.md) for the details and for third-party parts.
