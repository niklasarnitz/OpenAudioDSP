/* SPDX-License-Identifier: GPL-3.0-only */
#include "iir1084.h"

#include <limits.h>
#include <math.h>
#include <stdio.h>

volatile unsigned wing1084TestDone, wing1084TestFailure, wing1084TestWindows;
volatile double wing1084TestMaxError;

#define CHECK(condition) do { if (!(condition)) return __LINE__; } while (0)

#ifndef WING1084_TARGET
static double round40(double x) { return wingF40Unpack(wingF40Pack(x)); }

/* Numerical DF2T model, not a DMA simulator. Round products and accumulations
 * to 40 bits; exact ADSP MAC scheduling/exception behavior is not assumed. */
static void model(Wing1084Channel *ch, WingF40 samples[WING_BLOCK]) {
    for (unsigned b = 0; b < ch->sections; ++b) {
        WingF40 *v = ch->coeff[b];
        double b0 = wingF40Unpack(v[B0]), b1 = wingF40Unpack(v[B1]), b2 = wingF40Unpack(v[B2]);
        double a1 = wingF40Unpack(v[NEG_A1]), a2 = wingF40Unpack(v[NEG_A2]);
        double d1 = wingF40Unpack(v[D1]), d2 = wingF40Unpack(v[D2]);
        for (unsigned n = 0; n < WING_BLOCK; ++n) {
            double x = wingF40Unpack(samples[n]);
            double y = round40(round40(b0*x) + d1);
            d1 = round40(round40(round40(b1*x) + d2) + round40(a1*y));
            d2 = round40(round40(b2*x) + round40(a2*y));
            samples[n] = wingF40Pack(y);
        }
        v[D1] = wingF40Pack(d1);
        v[D2] = wingF40Pack(d2);
    }
}
#endif

static int layout(void) {
    WingF40 a = wingF40Pack(1.0), b = wingF40Pack(-2.0), c = wingF40Pack(1.0 + 0x1p-30);
    CHECK(sizeof(WingF40) * CHAR_BIT == 64 && offsetof(WingF40, hi) * CHAR_BIT == 32);
    CHECK(a.lo == 0x80000000u && a.hi == 0x3fu);
    CHECK(b.lo == 0 && b.hi == 0xc0u);
    CHECK(c.lo == 0x80000002u && c.hi == 0x3fu);
    CHECK(wingF40Unpack((WingF40){c.lo, c.hi | 0xabcdef00u}) == 1.0 + 0x1p-30);
    CHECK(wingF40Pack(1.0 + 0x1p-32).lo == 0x80000000u); /* ties to even */
    CHECK(wingF40Pack(1.0 + 3*0x1p-32).lo == 0x80000002u);
    CHECK(wingF40Unpack(wingF40Pack(2.0 - 0x1p-32)) == 2.0); /* exponent carry */

    uint32_t tcb[WING1084_TCB_WORDS];
    const uint32_t expected[] = {0x1220c,84,1,0x93000,0xc0100,32,1,0xc0100,
                                 0xb2000,32,1,0xb2000,0x3c005};
    wing1084Tcb(tcb, 6, 0x9220c, 0x93000, 0xb2000, 0xc0100);
    for (unsigned i = 0; i < WING1084_TCB_WORDS; ++i) CHECK(tcb[i] == expected[i]);
    return 0;
}

static int selection(void) {
    const unsigned last[] = {55}, duplicate[] = {9, 9}, returnSlot[] = {12, 56};
    const unsigned outOfRange[] = {64}, two[] = {0, 55};
    Eq1084Settings settings[2] = {{0}, {0}};
    Wing1084Plan plan;
    CHECK(wing1084Prepare(&plan, 1, last, settings));
    CHECK(!wing1084Prepare(&plan, 0, NULL, NULL));
    CHECK(!wing1084Prepare(&plan, 3, NULL, NULL));
    CHECK(!wing1084Prepare(&plan, 2, duplicate, settings));
    CHECK(!wing1084Prepare(&plan, 2, returnSlot, settings));
    CHECK(!wing1084Prepare(&plan, 1, outOfRange, settings));
    settings[1].midHz = 1;
    CHECK(!wing1084Prepare(&plan, 2, two, settings));
    CHECK(plan.channels == 1 && plan.channel[0].lane == 3 && plan.channel[0].offset == 7);

    settings[0].input = EQ1084_INPUT_OFF;
    CHECK(wing1084Prepare(&plan, 1, last, settings));
    static Wing1084Block block;
    WingF40 packed[WING_BLOCK];
    for (unsigned n = 0; n < WING_BLOCK; ++n) packed[n] = wingF40Pack(0.5);
    block.lane[3][6] = 1;
    wing1084Scatter(&plan.channel[0], packed, &block);
    for (unsigned n = 0; n < WING_BLOCK; ++n) CHECK(block.lane[3][16 * n + 7] == 0);
    CHECK(block.lane[3][6] == 1);
    return 0;
}

static int precision(void) {
    const unsigned strips[] = {39};
    const Eq1084Settings settings[] = {{.eqEnabled = true, .lowHz = 35, .lowDb = 16}};
    Wing1084Plan plan;
    CHECK(wing1084Prepare(&plan, 1, strips, settings));
    const WingF40 *v = plan.channel[0].coeff[0];
    double b0 = wingF40Unpack(v[B0]), b1 = wingF40Unpack(v[B1]), b2 = wingF40Unpack(v[B2]);
    double a1 = wingF40Unpack(v[NEG_A1]), a2 = wingF40Unpack(v[NEG_A2]);
    double dc40 = (b0 + b1 + b2) / (1 - a1 - a2);
    double dc32 = ((double)(float)b0 + (float)b1 + (float)b2) / (1 - (double)(float)a1 - (float)a2);
    double target = pow(10.0, 16.0/20);
    CHECK(fabs(dc40 / target - 1) < 0.0001);
    CHECK(fabs(dc32 - target) > 10 * fabs(dc40 - target));
#ifndef WING1084_TARGET
    printf("35 Hz +16 dB shelf DC: ideal %.9f, packed40 %.9f, float32-padded %.9f\n", target, dc40, dc32);
#endif
    return 0;
}

static int stream(unsigned channels, const unsigned strips[], bool identity) {
    Eq1084Settings s[WING1084_MAX_CHANNELS] = {
        {.eqEnabled = true, .highPassHz = 45, .lowPassHz = 18000, .lowHz = 35,
         .midHz = 360, .highHz = 10000, .lowDb = 16, .midDb = 18, .highDb = -16, .highQ = true},
        {.eqEnabled = true, .highPassHz = 70, .lowPassHz = 6000, .lowHz = 60,
         .midHz = 1600, .highHz = 12000, .lowDb = -14, .midDb = -11, .highDb = 8,
         .input = EQ1084_LINE, .inputGainDb = 5, .invertPolarity = true, .analogEnabled = true}
    };
    Wing1084Plan plan;
    Eq1084 oracle[WING1084_MAX_CHANNELS];
    static Wing1084Block block, original;
    for (unsigned i = 0; i < channels; ++i)
        if (identity) s[i] = (Eq1084Settings){0};
    CHECK(wing1084Prepare(&plan, channels, strips, s));
    CHECK(plan.channels == channels);
    for (unsigned i = 0; i < channels; ++i) {
        CHECK(plan.channel[i].lane == strips[i] / WING_LANE_SLOTS);
        CHECK(plan.channel[i].offset == strips[i] % WING_LANE_SLOTS);
        CHECK(plan.channel[i].sections == (identity ? 1u : 6u));
        CHECK(eq1084Configure(&oracle[i], &s[i], WING_SAMPLE_RATE));
    }
#ifdef WING1084_TARGET
    CHECK(wing1084DmaStart(&plan));
#endif
    const double scale = 268435456.0;
    for (unsigned w = 0; w < (identity ? 4u : 192u); ++w) {
        for (unsigned l = 0; l < WING_RX_LANES; ++l)
            for (unsigned i = 0; i < WING_LANE_WORDS; ++i)
                block.lane[l][i] = (int32_t)i * -4457011 - (int32_t)l * 37561913 - 175131983;
        float expected[WING1084_MAX_CHANNELS][WING_BLOCK];
        for (unsigned c = 0; c < channels; ++c) {
            unsigned lane = strips[c] / WING_LANE_SLOTS, offset = strips[c] % WING_LANE_SLOTS;
            for (unsigned n = 0; n < WING_BLOCK; ++n) {
                unsigned index = n * WING_LANE_SLOTS + offset;
                if (identity) {
                    if (n == 0) block.lane[lane][index] = INT32_MAX;
                    if (n == 1) block.lane[lane][index] = INT32_MIN;
                } else {
                    unsigned t = w * WING_BLOCK + n;
                    double x = t < 768 ? (t == c ? (c ? -0.45 : 0.8) : 0) :
                        0.24*sin((c ? 0.017 : 0.0046)*t) + 0.07*cos((c ? 2.3 : 0.89)*t);
                    int32_t q = (int32_t)(x * scale);
                    block.lane[lane][index] = q;
                    expected[c][n] = (float)(q / scale);
                }
            }
            if (!identity) eq1084Process(&oracle[c], expected[c], WING_BLOCK);
        }
        original = block;
#ifdef WING1084_TARGET
        CHECK(wing1084DmaBlock(&block));
#else
        for (unsigned i = 0; i < plan.channels; ++i) {
            WingF40 packed[WING_BLOCK];
            wing1084Gather(&plan.channel[i], &block, packed);
            unsigned lane = strips[i] / WING_LANE_SLOTS, offset = strips[i] % WING_LANE_SLOTS;
            for (unsigned n = 0; n < WING_BLOCK; ++n) {
                WingF40 ref = wingF40Pack(original.lane[lane][n * WING_LANE_SLOTS + offset] / scale);
                CHECK(packed[n].lo == ref.lo && packed[n].hi == ref.hi);
            }
            model(&plan.channel[i], packed);
            wing1084Scatter(&plan.channel[i], packed, &block);
        }
#endif
        for (unsigned l = 0; l < WING_RX_LANES; ++l) {
            for (unsigned i = 0; i < WING_LANE_WORDS; ++i) {
                unsigned strip = l * WING_LANE_SLOTS + i % WING_LANE_SLOTS;
                unsigned c = 0;
                while (c < channels && strips[c] != strip) ++c;
                if (!identity && c < channels) {
                    double error = fabs(block.lane[l][i] / scale - expected[c][i / WING_LANE_SLOTS]);
                    if (error > wing1084TestMaxError) wing1084TestMaxError = error;
                    CHECK(error < 2e-5);
                } else CHECK(block.lane[l][i] == original.lane[l][i]);
            }
        }
        ++wing1084TestWindows;
    }
    return 0;
}

int main(void) {
    static const struct { unsigned channels, strips[WING1084_MAX_CHANNELS]; } cases[] = {
        {1, {0}}, {1, {32}}, {1, {55}}, {2, {2, 11}}, {2, {15, 16}},
        {2, {37, 5}}, {2, {55, 23}}, {2, {48, 31}}
    };
    int result = layout();
    if (!result) result = selection();
    if (!result) result = precision();
    for (unsigned strip = 0; strip < WING_STRIPS && !result; ++strip)
        result = stream(1, &strip, true);
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]) && !result; ++i) {
        result = stream(cases[i].channels, cases[i].strips, true);
        if (!result) result = stream(cases[i].channels, cases[i].strips, false);
    }
    wing1084TestFailure = result;
    wing1084TestDone = 1;
#ifdef WING1084_TARGET
    for (;;) {} /* Inspect volatile result symbols in CCES; no board I/O. */
#else
    if (result) fprintf(stderr, "WING 1084 host model failed at iir1084_test.c:%d\n", result);
    else printf("WING DSP1 1084 host model: %u windows, 56 strips and same/cross-lane pairs, max |error| vs SVF %.9g FS\n",
                (unsigned)wing1084TestWindows, (double)wing1084TestMaxError);
    return result != 0;
#endif
}
