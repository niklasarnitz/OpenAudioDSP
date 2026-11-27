/* SPDX-License-Identifier: GPL-3.0-only */
#include "channel_eq1084.h"
#include "openaudiodsp/eq1084.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static void test_live_gain_edit(void) {
    static float samples[MAX_CHAN_FPGA][SAMPLES_IN_BUFFER];
    float before[] = {1, 0, 0, 0, 110, 0, 0, 10, 0, 0, 0};
    float after[] = {1, 0, 0, 0, 110, 0, 0, 10.5f, 0, 0, 0};
    const unsigned edited = 0, unchanged = 1;
    assert(channelEq1084Configure(edited, 11, before, 48000));
    assert(channelEq1084Configure(unchanged, 11, before, 48000));
    double peak = 0.0, firstDifference = 0.0;
    for (unsigned offset = 0; offset < 9600; offset += SAMPLES_IN_BUFFER) {
        if (offset == 4800) assert(channelEq1084Configure(edited, 11, after, 48000));
        for (unsigned n = 0; n < SAMPLES_IN_BUFFER; ++n) {
            const float sample = (float)(0.251188643 * sin(6.283185307179586 * (offset + n) / 480.0));
            samples[edited][n] = samples[unchanged][n] = sample * FLOAT_NORM_TO_INT32;
        }
        channelEq1084Process(samples);
        if (offset >= 4320 && offset < 4800) {
            for (unsigned n = 0; n < SAMPLES_IN_BUFFER; ++n)
                peak = fmax(peak, fabs(samples[unchanged][n]));
        }
        if (offset == 4800)
            firstDifference = fabs((double)samples[edited][0] - samples[unchanged][0]);
    }
    const double db = 20.0 * log10(firstDifference / peak);
    fprintf(stderr, "1084 0.5 dB edit first-sample delta vs steady peak: %.2f dB\n", db);
    assert(firstDifference > 0.0 && db < -20.0);
    channelEq1084Disable(edited);
    channelEq1084Disable(unchanged);
}

static void test_extended_packet(void) {
    static float samples[MAX_CHAN_FPGA][SAMPLES_IN_BUFFER];
    const unsigned active = 0, dry = 1;
    float words[] = {1, 0, 360, 0, 0, 0, 0, 0, 0, 0, 0, 44100};
    assert(channelEq1084Configure(active, 12, words, 48000));
    double in = 0.0, out = 0.0;
    /* 2,450 samples are exactly twenty cycles at 360 Hz / 44.1 kHz. */
    for (unsigned offset = 0; offset < 5000; offset += SAMPLES_IN_BUFFER) {
        for (unsigned n = 0; n < SAMPLES_IN_BUFFER; ++n) {
            const float value = (float)(0.25 * sin(6.283185307179586 * 360.0 * (offset + n) / 44100.0));
            samples[active][n] = samples[dry][n] = value * FLOAT_NORM_TO_INT32;
        }
        channelEq1084Process(samples);
        for (unsigned n = 0; n < SAMPLES_IN_BUFFER; ++n) {
            if (offset + n < 2450 || offset + n >= 4900) continue;
            const double x = samples[dry][n], y = samples[active][n];
            in += x * x;
            out += y * y;
        }
    }
    const double db = 10.0 * log10(out / in);
    fprintf(stderr, "1084 360 Hz HPF, 44.1 kHz wire rate: %.3f dB\n", db);
    assert(fabs(db + 3.0103) < 0.02);

    words[0] = 0;
    words[10] = 1;
    assert(channelEq1084Configure(active, 12, words, 48000));
    for (unsigned n = 0; n < SAMPLES_IN_BUFFER; ++n) samples[active][n] = 0.5f * FLOAT_NORM_TO_INT32;
    channelEq1084Process(samples);
#ifdef EQ1084_EXPERIMENTAL_ANTIALIAS
    // Allow the interpolator and decimator to reach DC steady state.
    for (unsigned n = 0; n < SAMPLES_IN_BUFFER; ++n) samples[active][n] = 0.5f * FLOAT_NORM_TO_INT32;
    channelEq1084Process(samples);
#endif
    /* Constant DC survives the bypassed HPF, but the analog cubic is active. */
    for (unsigned n = 0; n < SAMPLES_IN_BUFFER; ++n) {
        float y = samples[active][n] * INT32_TO_FLOAT_NORM;
        assert(y > 0.499f && y < 0.4995f);
    }
    const float bypass[] = {0};
    assert(channelEq1084Configure(active, 1, bypass, 48000));
    /* A fresh sample must now pass through without saturation. */
    samples[active][0] = 0.5f * FLOAT_NORM_TO_INT32;
    channelEq1084Process(samples);
    assert(samples[active][0] == 0.5f * FLOAT_NORM_TO_INT32);
}

static void test_deferred_updates(void) {
    enum { first = 0, cancelled = 3, last = MAX_CHAN_FPGA - 1 };
    static float samples[MAX_CHAN_FPGA][SAMPLES_IN_BUFFER];
    float analogOnly[] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 44100};
    const float bypass[] = {0};
    channelEq1084Queue(first, 1, bypass);
    channelEq1084Queue(first, 12, analogOnly);
    channelEq1084Queue(first, 2, analogOnly); // Bad length must not overwrite.
    channelEq1084Queue(cancelled, 12, analogOnly);
    channelEq1084Queue(last, 12, analogOnly);
    channelEq1084Disable(cancelled); // A newer PEQ packet wins.
    analogOnly[10] = 0; // SPI buffer can be reused immediately.

    const float dry = 0.5f * FLOAT_NORM_TO_INT32;
    for (unsigned n = 0; n < SAMPLES_IN_BUFFER; ++n)
        samples[first][n] = samples[cancelled][n] = samples[last][n] = dry;
    channelEq1084Process(samples);
    assert(samples[first][0] == dry && samples[last][0] == dry);
    assert(channelEq1084ApplyPending(48000) == first);
    channelEq1084Process(samples);
    assert(samples[first][0] < dry && samples[last][0] == dry);

    channelEq1084Queue(first, 1, bypass);
    assert(channelEq1084ApplyPending(48000) == last); // Repeated edits don't starve other channels.
    channelEq1084Process(samples);
    assert(samples[last][0] < dry && samples[cancelled][0] == dry);
    assert(channelEq1084ApplyPending(48000) == first);
    assert(channelEq1084ApplyPending(48000) == -1);
    channelEq1084Disable(last);
}

int main(void) {
    test_live_gain_edit();
    test_extended_packet();
    test_deferred_updates();
    enum { first = 2, last = MAX_CHAN_FPGA - 1 };
    float samples[MAX_CHAN_FPGA][SAMPLES_IN_BUFFER];
    float wordsA[] = {1, 0, 45, 14000, 35, 0, 0, 16, 0, 0, 0};
    float wordsB[] = {1, 1, 0, 0, 0, 1600, 12000, 0, -14, 9, 1};
    const float bypass[] = {0};
    Eq1084Settings a = {.eqEnabled = true, .highPassHz = 45, .lowPassHz = 14000, .lowHz = 35, .lowDb = 16};
    const Eq1084Settings b = {.eqEnabled = true, .highQ = true, .midHz = 1600, .highHz = 12000,
                             .midDb = -14, .highDb = 9, .analogEnabled = true};
    Eq1084 refA, refB;
    assert(!channelEq1084Configure(MAX_CHAN_FPGA, 11, wordsA, 48000));
    assert(eq1084Configure(&refA, &a, 48000));
    assert(eq1084Configure(&refB, &b, 48000));

    for (int block = 0; block < 64; ++block) {
        if (block == 1) assert(channelEq1084Configure(first, 11, wordsA, 48000));
        if (block == 2) assert(channelEq1084Configure(last, 11, wordsB, 48000));
        if (block == 3) {
            wordsA[4] = a.lowHz = 60;
            assert(channelEq1084Configure(first, 11, wordsA, 48000));
            assert(eq1084ReconfigureScaled(&refA, &a, 48000, 1.0f));
        }
        if (block == 4) {
            wordsB[5] = 1234;
            assert(!channelEq1084Configure(last, 11, wordsB, 48000));
        }
        if (block == 5) assert(channelEq1084Configure(first, 1, bypass, 48000));
        if (block == 20) channelEq1084Disable(last); // Stock PEQ selected again.

        float expectA[SAMPLES_IN_BUFFER], expectB[SAMPLES_IN_BUFFER];
        for (int n = 0; n < SAMPLES_IN_BUFFER; ++n) {
            expectA[n] = ((n * 7 + block) % 13 - 6) * 0.125f;
            expectB[n] = block < 4 ? ((n * 3 + block) % 17 - 8) * 0.125f : 0.0f;
            samples[first][n] = expectA[n] * FLOAT_NORM_TO_INT32;
            samples[last][n] = expectB[n] * FLOAT_NORM_TO_INT32;
            samples[first + 1][n] = -0.0f;
        }
        if (block >= 1 && block < 5) eq1084Process(&refA, expectA, SAMPLES_IN_BUFFER);
        if (block >= 2 && block < 20) eq1084Process(&refB, expectB, SAMPLES_IN_BUFFER);
        channelEq1084Process(samples);
        for (int n = 0; n < SAMPLES_IN_BUFFER; ++n) {
            assert(samples[first][n] * INT32_TO_FLOAT_NORM == expectA[n]);
            assert(samples[last][n] * INT32_TO_FLOAT_NORM == expectB[n]);
            assert(samples[first + 1][n] == 0 && signbit(samples[first + 1][n]));
        }
    }
    return 0;
}
