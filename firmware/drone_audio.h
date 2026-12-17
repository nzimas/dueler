/* SPDX-License-Identifier: GPL-3.0-only
 * Dueler, a firmware for the M-VAVE SMC-Mixer. Copyright (c) 2026 Nuno Zimas. */
#ifndef DRONE_AUDIO_H
#define DRONE_AUDIO_H

#include <stdbool.h>
#include <stdint.h>

void drone_audio_fader(unsigned strip, uint16_t position);
void drone_audio_play(bool enabled);
/* The panel while the drone firmware owns it: buttons, knobs and every LED. */
void drone_audio_button(unsigned button, bool down, bool shift);
void drone_audio_encoder(unsigned encoder, int steps);
void drone_audio_leds(void);

void drone_audio_begin(void);
void drone_audio_poll(void);

#endif
