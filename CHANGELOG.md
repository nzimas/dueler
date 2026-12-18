# Changelog

Dueler counts its releases as builds.

## Build 18 (2026-12-18)

- USB audio works on older Linux hosts, among them the TRIMUI Brick running
  [Amalthea](https://nzimas.github.io/amalthea/): the audio interfaces come before the serial and MIDI ones.
  Amalthea 222 or later shows the Mixer as DUELER.
- Over USB the Mixer is called Dueler everywhere: the device, its sound input, its MIDI port and its console. It
  was "SMC-Mixer Drone". A Mac may ask once more to allow the accessory, and a DAW may need the new sound input
  picked again.
- Builds 16 and 17 were steps towards this one and were not released.

## Build 15, first public release (2026-12-17)

- The Bluetooth button switches Bluetooth on and off only when held for a second, so a stray tap during a
  performance cannot cut the speaker off. Shift or Play pressed during the hold cancels it.
- Browser installer: from M-VAVE's firmware without extra hardware, and updates that keep your settings and
  sessions.

## Build 14 (2026-12-17)

- The firmware is called Dueler.
- The mixed path (Shift + Right): drones on strips 1–4, circuits on strips 5–8, each half with its own recipes.
  The circuits have no clock and no pattern: they run on charge, discharge at random, set each other off with
  sudden bursts, feed on what they hear and trip when they overload. Eight circuit recipes: sparks, drops,
  metal, breath, motors, feedback, earth, glass circuit. The two halves hear each other both ways.
- Right in the mixed path: a tap draws new drones, a hold new circuits; each half plays on while the other
  changes. In the drone path a hold still morphs.
- Strips 5–8 in the mixed path: the third button links a circuit to its neighbour (hold it and turn the knob to
  set how long a discharge lasts), the bottom button holds its gate open.
- Master volume on Shift + knob 8, with drive into warm saturation above halfway, shown as a bar.
- DJ filter on Shift + knob 7: a resonant low-pass to the left, a resonant high-pass to the right, shown as a
  dot moving from the centre.
- The earlier rhythm path is gone. Drone sessions from before still load.

## Build 13

- The Bluetooth button switches Bluetooth on and off. Off at every start; on, it searches for the strongest
  speaker and falls back to the last one it played to.

## Builds 11–12

- Key changes move one strip at a time over about 3 seconds, like a choir moving to a new chord voice by voice.

## Before build 11

- Eight drone strips feeding each other, 19 drone recipes, 39 scales and a keyboard in them, metamorphosis,
  bipolar modulation, the plate reverb, the gesture recorder, eight sessions, and stereo audio over Bluetooth and
  USB.
