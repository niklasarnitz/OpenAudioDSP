/* SPDX-License-Identifier: GPL-3.0-only */
#include "channel_eqp1a.h"

#include "openaudiodsp/eqp1a.h"

static Eqp1a channels[MAX_CHAN_FPGA];
static unsigned char active[MAX_CHAN_FPGA];
static unsigned activeCount;

static unsigned activeIndex(unsigned channel) {
    unsigned i = 0;
    while (i < activeCount && active[i] != channel) ++i;
    return i;
}

void channelEqp1aDisable(unsigned channel) {
    const unsigned i = activeIndex(channel);
    if (i < activeCount) active[i] = active[--activeCount];
}

bool channelEqp1aConfigure(unsigned channel, unsigned count, const float words[]) {
    if (channel >= MAX_CHAN_FPGA) return false;
    if (count == 1 && words[0] == 0.0f) {
        channelEqp1aDisable(channel);
        return true;
    }
    if (count != 1 + EQP1A_COEFFS || words[0] != 1.0f) return false;

    /* A channel that switches to the EQP-1A starts from silence; one that runs it glides. */
    const bool running = activeIndex(channel) < activeCount;
    if (!eqp1aConfigure(&channels[channel], &words[1], running)) return false;
    if (!running) active[activeCount++] = channel;
    return true;
}

#pragma optimize_for_speed
void channelEqp1aProcess(float samples[][SAMPLES_IN_BUFFER]) {
    for (unsigned i = 0; i < activeCount; ++i) {
        const unsigned channel = active[i];
        eqp1aProcess(&channels[channel], samples[channel], SAMPLES_IN_BUFFER);
    }
}
