/* SPDX-License-Identifier: GPL-3.0-only */
#include "channel_eq1084.h"

#include "openaudiodsp/eq1084.h"
#include <string.h>

static Eq1084 channels[MAX_CHAN_FPGA];
static float rates[MAX_CHAN_FPGA];
static unsigned char active[MAX_CHAN_FPGA];
static unsigned activeCount;

static float pending[MAX_CHAN_FPGA][12];
static unsigned char pendingWords[MAX_CHAN_FPGA];
static unsigned pendingCount, nextPending;

static unsigned activeIndex(unsigned channel) {
    unsigned i = 0;
    while (i < activeCount && active[i] != channel) ++i;
    return i;
}

void channelEq1084Disable(unsigned channel) {
    if (channel >= MAX_CHAN_FPGA) return;
    if (pendingWords[channel]) {
        pendingWords[channel] = 0;
        --pendingCount;
    }
    const unsigned i = activeIndex(channel);
    if (i < activeCount) active[i] = active[--activeCount];
}

void channelEq1084Queue(unsigned channel, unsigned count, const float words[]) {
    if (channel >= MAX_CHAN_FPGA ||
        (count != 11 && count != 12 && (count != 1 || words[0] != 0.0f))) return;
    if (!pendingWords[channel]) ++pendingCount;
    memcpy(pending[channel], words, count * sizeof(float));
    pendingWords[channel] = count;
}

int channelEq1084ApplyPending(float sampleRate) {
    if (!pendingCount) return -1;
    unsigned channel = nextPending;
    while (!pendingWords[channel]) {
        if (++channel == MAX_CHAN_FPGA) channel = 0;
    }
    nextPending = channel + 1 == MAX_CHAN_FPGA ? 0 : channel + 1;
    const unsigned count = pendingWords[channel];
    pendingWords[channel] = 0;
    --pendingCount;
    return channelEq1084Configure(channel, count, pending[channel], sampleRate) ? (int)channel : -1;
}

bool channelEq1084Configure(unsigned channel, unsigned count, const float words[], float sampleRate) {
    if (channel >= MAX_CHAN_FPGA) return false;
    if (count == 1 && words[0] == 0.0f) {
        channelEq1084Disable(channel);
        return true;
    }
    if ((count != 11 && count != 12) ||
        (words[0] != 1.0f && (count != 12 || words[0] != 0.0f)) ||
        (words[1] != 0.0f && words[1] != 1.0f) || (words[10] != 0.0f && words[10] != 1.0f)) return false;
    if (count == 12) sampleRate = words[11];

    unsigned hz[5];
    for (unsigned i = 0; i < 5; ++i) {
        const float word = words[2 + i];
        if (!(word >= 0.0f && word <= 18000.0f) || word != (unsigned)word) return false;
        hz[i] = (unsigned)word;
    }
    const Eq1084Settings settings = {
        .eqEnabled = words[0] != 0.0f, .highQ = words[1] != 0.0f,
        .highPassHz = hz[0], .lowPassHz = hz[1], .lowHz = hz[2], .midHz = hz[3], .highHz = hz[4],
        .lowDb = words[7], .midDb = words[8], .highDb = words[9], .analogEnabled = words[10] != 0.0f
    };
    const bool wasActive = activeIndex(channel) < activeCount;
    const bool ok = wasActive && rates[channel] == sampleRate
        ? eq1084ReconfigureScaled(&channels[channel], &settings, sampleRate, FLOAT_NORM_TO_INT32)
        : eq1084ConfigureScaled(&channels[channel], &settings, sampleRate, FLOAT_NORM_TO_INT32);
    if (!ok) return false;
    rates[channel] = sampleRate;
    if (!settings.eqEnabled && !settings.analogEnabled) channelEq1084Disable(channel);
    else if (!wasActive) active[activeCount++] = channel;
    return true;
}

#pragma optimize_for_speed
void channelEq1084Process(float samples[][SAMPLES_IN_BUFFER]) {
    for (unsigned i = 0; i < activeCount; ++i) {
        const unsigned channel = active[i];
        eq1084Process(&channels[channel], samples[channel], SAMPLES_IN_BUFFER);
    }
}
