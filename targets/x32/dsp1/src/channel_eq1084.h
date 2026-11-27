/* SPDX-License-Identifier: GPL-3.0-only */
#ifndef X32_CHANNEL_EQ1084_H
#define X32_CHANNEL_EQ1084_H

#include <stdbool.h>

#include "defines.h"

/* A successful 'n' packet replaces the PEQ, including when bypassed. */
bool channelEq1084Configure(unsigned channel, unsigned count, const float words[], float sampleRate);
void channelEq1084Queue(unsigned channel, unsigned count, const float words[]);
/* Apply at most one update; return the channel only on success. */
int channelEq1084ApplyPending(float sampleRate);
void channelEq1084Disable(unsigned channel);
void channelEq1084Process(float samples[][SAMPLES_IN_BUFFER]);

#endif
