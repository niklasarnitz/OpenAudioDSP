/* SPDX-License-Identifier: GPL-3.0-only */
#ifndef X32_CHANNEL_EQP1A_H
#define X32_CHANNEL_EQP1A_H

#include <stdbool.h>

#include "defines.h"

/* 'p' packet: {0} switches the EQP-1A off; {1, coefficients[EQP1A_COEFFS]}
 * replaces the PEQ (and a 1084), gliding when the channel already runs the EQP-1A. */
bool channelEqp1aConfigure(unsigned channel, unsigned count, const float words[]);
void channelEqp1aDisable(unsigned channel);
void channelEqp1aProcess(float samples[][SAMPLES_IN_BUFFER]);

#endif
