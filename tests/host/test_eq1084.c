/* SPDX-License-Identifier: GPL-3.0-only */
#include "openaudiodsp/eq1084.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define PI 3.14159265358979323846
#define LENGTH(a) (sizeof(a) / sizeof((a)[0]))

static void near(double actual, double expected, double tolerance) {
    if (!(fabs(actual - expected) <= tolerance)) {
        fprintf(stderr, "1084: got %.6f, wanted %.6f ± %.6f\n", actual, expected, tolerance);
        assert(0);
    }
}

/* Measure the transfer function from streamed output, not stored coefficients. */
static double response(Eq1084Settings s, float rate, double hz) {
    Eq1084 eq;
    assert(eq1084Configure(&eq, &s, rate));
    double re = 0.0, im = 0.0;
    double w = 2.0 * PI * hz / rate;
    for (int offset = 0; offset < 16384; offset += 16) {
        float block[16] = {0};
        if (!offset) block[0] = 1.0f;
        eq1084Process(&eq, block, LENGTH(block));
        for (int i = 0; i < 16; ++i) {
            re += block[i] * cos(w * (i + offset));
            im += block[i] * sin(w * (i + offset));
        }
    }
    return 20.0 * log10(hypot(re, im));
}

static void test_responses(float rate) {
    const unsigned hp[] = {45, 70, 160, 360};
    const unsigned lp[] = {6000, 8000, 10000, 14000, 18000};
    const unsigned low[] = {35, 60, 110, 220};
    const unsigned mid[] = {360, 700, 1600, 3200, 4800, 7200};
    const unsigned high[] = {10000, 12000, 16000};
    for (size_t i = 0; i < LENGTH(hp); ++i) {
        Eq1084Settings s = {.eqEnabled = true, .highPassHz = hp[i]};
        near(response(s, rate, hp[i]), -3.0103, 0.01);
        near(response(s, rate, hp[i] * 4), 0.0, 0.01);
    }
    for (size_t i = 0; i < LENGTH(lp); ++i) {
        Eq1084Settings s = {.eqEnabled = true, .lowPassHz = lp[i]};
        near(response(s, rate, lp[i]), -3.0103, 0.01);
        near(response(s, rate, lp[i] * 0.25), 0.0, 0.01);
    }
    // A two-octave stopband ratio in the analog prototype, mapped to digital.
    // This rejects two poles or three identical first-order poles.
    const double stop = -10.0 * log10(1.0 + 4096.0);
    Eq1084Settings s = {.eqEnabled = true, .highPassHz = 360};
    near(response(s, rate, rate / PI * atan(tan(PI * 360 / rate) / 4)), stop, 0.2);
    s = (Eq1084Settings){.eqEnabled = true, .lowPassHz = 6000};
    near(response(s, rate, rate / PI * atan(4 * tan(PI * 6000 / rate))), stop, 0.01);

    for (size_t i = 0; i < LENGTH(low); ++i) {
        s = (Eq1084Settings){.eqEnabled = true, .lowHz = low[i], .lowDb = 30};
        near(response(s, rate, 0), 16.0, 0.01);
        near(response(s, rate, low[i]), 8.0, 0.01);
        near(response(s, rate, rate * 0.5), 0.0, 0.01);
    }
    for (size_t i = 0; i < LENGTH(mid); ++i) {
        s = (Eq1084Settings){.eqEnabled = true, .midHz = mid[i], .midDb = 30};
        near(response(s, rate, mid[i]), 12.0, 0.02);
        s.highQ = true;
        s.midDb = -30;
        near(response(s, rate, mid[i]), -18.0, 0.04);
        near(response(s, rate, 0), 0.0, 0.02);
    }
    for (size_t i = 0; i < LENGTH(high); ++i) {
        s = (Eq1084Settings){.eqEnabled = true, .highHz = high[i], .highDb = -30};
        near(response(s, rate, 0), 0.0, 0.01);
        near(response(s, rate, high[i]), -8.0, 0.01);
        near(response(s, rate, rate * 0.5), -16.0, 0.01);
    }
}

static void test_mid_shape(void) {
    // Check behavior at the published detent and off center rather than
    // claiming the circuit approximation matches an original hardware trace.
    Eq1084Settings s = {.eqEnabled = true, .midHz = 4800, .midDb = 8};
    near(response(s, 48000, 4800), 8.0, 0.01);
    double normal = response(s, 48000, 2000);
    assert(normal > 1.0 && normal < 7.0);
    s.highQ = true;
    near(response(s, 48000, 4800), 8.0, 0.01);
    double narrow = response(s, 48000, 2000);
    assert(narrow < normal - 0.4);
    assert(response(s, 48000, 5191.06) < 7.99);
    s.midDb = -8;
    near(response(s, 48000, 2000), -narrow, 0.01);
}

static void test_stream_and_switches(void) {
    const Eq1084Settings all = {
        .eqEnabled = true, .highPassHz = 70, .lowPassHz = 14000,
        .lowHz = 110, .lowDb = 10, .midHz = 1600, .midDb = -8,
        .highHz = 12000, .highDb = 6
    };
    Eq1084Settings s = all;
    Eq1084 a, b;
    float input[127], full[127], split[127];
    for (size_t i = 0; i < LENGTH(input); ++i) input[i] = (float)((int)(i % 13) - 8) / 64.0f;
    memcpy(full, input, sizeof(input));
    memcpy(split, input, sizeof(input));
    assert(eq1084Configure(&a, &all, 48000));
    assert(eq1084Configure(&b, &all, 48000));
    eq1084Process(&a, full, LENGTH(full));
    eq1084Process(&b, split, 31);
    s.highPassHz = 50; // The web listing's HP detent is not in the Classic manual.
    assert(!eq1084Configure(&b, &s, 48000));
    eq1084Process(&b, NULL, 0);
    eq1084Process(&b, split + 31, LENGTH(split) - 31);
    assert(memcmp(full, split, sizeof(full)) == 0);
    assert(memcmp(input, full, sizeof(full)) != 0);
    eq1084Reset(&b);
    memcpy(split, input, sizeof(input));
    eq1084Process(&b, split, LENGTH(split));
    assert(memcmp(full, split, sizeof(full)) == 0);

    s = all;
    s.eqEnabled = false;
    assert(eq1084Configure(&a, &s, 48000));
    memcpy(full, input, sizeof(input));
    eq1084Process(&a, full, LENGTH(full));
    assert(memcmp(input, full, sizeof(full)) == 0);
    s = (Eq1084Settings){.eqEnabled = true, .lowHz = 35, .midHz = 7200, .highHz = 16000};
    assert(eq1084Configure(&a, &s, 48000));
    eq1084Process(&a, full, LENGTH(full));
    assert(memcmp(input, full, sizeof(full)) == 0);
    a = (Eq1084){0};
    eq1084Process(&a, full, LENGTH(full));
    assert(memcmp(input, full, sizeof(full)) == 0);

    s = (Eq1084Settings){.input = EQ1084_LINE, .inputGainDb = -10, .invertPolarity = true};
    assert(eq1084Configure(&a, &s, 48000));
    eq1084Process(&a, full, LENGTH(full));
    for (size_t i = 0; i < LENGTH(full); ++i) near(full[i], -input[i] / sqrt(10.0), 1e-8);
    s = (Eq1084Settings){.input = EQ1084_MIC, .inputGainDb = 80};
    assert(eq1084Configure(&a, &s, 48000));
    float small = 0.00005f;
    eq1084Process(&a, &small, 1);
    near(small, 0.5, 1e-7);
    s.inputGainDb = 77;
    assert(!eq1084Configure(&a, &s, 48000));
    s.input = EQ1084_INPUT_OFF;
    assert(eq1084Configure(&a, &s, 48000));
    eq1084Process(&a, full, LENGTH(full));
    for (size_t i = 0; i < LENGTH(full); ++i) assert(full[i] == 0.0f);
    assert(!eq1084Configure(&a, &all, 32000));
    s.highDb = NAN;
    assert(!eq1084Configure(&a, &s, 48000));
}

static void test_saturation(void) {
    Eq1084Settings s = {.analogEnabled = true};
    Eq1084 eq;
    const double amplitude = pow(10.0, (20.0 - 24.0) / 20.0);
    assert(eq1084Configure(&eq, &s, 48000)); // EQ out, output amp still in path
    double h1 = 0.0, h3 = 0.0;
    int delay = 0;
#ifdef EQ1084_EXPERIMENTAL_ANTIALIAS
    delay = 7;
#endif
    for (int i = 0; i < 96; ++i) {
        double angle = 2.0 * PI * i / 48.0;
        float y = (float)(amplitude * sin(angle));
        eq1084Process(&eq, &y, 1);
        const double outAngle = 2.0 * PI * (i - delay) / 48.0;
        if (i >= 48) {
            h1 += y * sin(outAngle);
            h3 += y * sin(3.0 * outAngle);
        }
    }
    near(fabs(h3 / h1), 0.0005, 0.00001);

    float y[] = {0.0f, 0.1f, 0.9f, 1.0f, 1.5f, 3.0f, -3.0f};
#ifdef EQ1084_EXPERIMENTAL_ANTIALIAS
    for (size_t i = 0; i < LENGTH(y); ++i) {
        float dc[16];
        for (size_t j = 0; j < LENGTH(dc); ++j) dc[j] = y[i];
        eq1084Process(&eq, dc, LENGTH(dc));
        y[i] = dc[LENGTH(dc) - 1];
    }
#else
    eq1084Process(&eq, y, LENGTH(y));
#endif
    near(y[0], 0.0, 0.0);
    near(y[1], 0.1, 0.0001);
    assert(y[2] < y[3] && y[3] < 1.0f);
    assert(y[4] > y[3] && y[4] < y[5]);
    near(y[5], pow(10.0, (27.0 - 24.0) / 20.0), 0.000001);
    near(y[6], -y[5], 0.0);

    s.input = EQ1084_LINE;
    s.inputGainDb = 20;
    s.invertPolarity = true;
    assert(eq1084Configure(&eq, &s, 48000));
#ifdef EQ1084_EXPERIMENTAL_ANTIALIAS
    float dc[16];
    for (size_t i = 0; i < LENGTH(dc); ++i) dc[i] = 0.15f;
    eq1084Process(&eq, dc, LENGTH(dc));
    float input = dc[LENGTH(dc) - 1];
#else
    float input = 0.15f;
    eq1084Process(&eq, &input, 1);
#endif
    near(input, -y[4], 0.000001);
    s.input = EQ1084_INPUT_OFF;
    assert(eq1084Configure(&eq, &s, 48000));
    eq1084Process(&eq, &input, 1);
    near(input, 0.0, 0.0);
}

#ifdef EQ1084_EXPERIMENTAL_ANTIALIAS
static void test_folded_third_harmonic(void) {
    const Eq1084Settings settings = {.eqEnabled = true, .analogEnabled = true,
                                     .highHz = 10000, .highDb = 16.0f};
    Eq1084 eq;
    assert(eq1084Configure(&eq, &settings, 48000));
    double fundamental[2] = {0}, alias[2] = {0};
    for (unsigned block = 0; block < 260; ++block) {
        float samples[16];
        for (unsigned n = 0; n < LENGTH(samples); ++n)
            samples[n] = (float)(0.251188643 * sin(2.0 * PI * 5.0 * n / 16.0));
        eq1084Process(&eq, samples, LENGTH(samples));
        if (block < 256) continue;
        for (unsigned n = 0; n < LENGTH(samples); ++n) {
            const double theta = 2.0 * PI * n / 16.0;
            fundamental[0] += samples[n] * cos(5.0 * theta);
            fundamental[1] += samples[n] * sin(5.0 * theta);
            alias[0] += samples[n] * cos(theta);
            alias[1] += samples[n] * sin(theta);
        }
    }
    const double level = hypot(fundamental[0], fundamental[1]);
    assert(level > 40.0); // Reject silence or an overly attenuated signal.
    assert(hypot(alias[0], alias[1]) / level < pow(10.0, -50.0 / 20.0));
}
#endif

int main(void) {
    test_responses(44100);
    test_responses(48000);
    test_responses(96000);
    test_mid_shape();
    test_stream_and_switches();
    test_saturation();
#ifdef EQ1084_EXPERIMENTAL_ANTIALIAS
    test_folded_third_harmonic();
#endif
    puts("1084 response and streaming tests passed");
    return 0;
}
