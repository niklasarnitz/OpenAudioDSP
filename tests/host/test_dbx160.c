/* SPDX-License-Identifier: GPL-3.0-only */
#include "openaudiodsp/compressor.h"
#include "openaudiodsp/dbx160.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define N OPENAUDIODSP_DBX160_BLOCK_SAMPLES
#define FS 48000.0f
#define BLOCK_SECONDS ((float)N / FS)

/* Settings as the control owner computes them, from dB values. */
static sDbx160 make(float thresholdDb, float ratio, float makeupDb) {
    float tau = 10.0f / logf(10.0f) / 120.0f; /* 120 dB/s release */
    sDbx160 s;
    dbx160Configure(&s, thresholdDb / 10.0f * log2f(10.0f),
                    isinf(ratio) ? 0.5f : 0.5f * (1.0f - 1.0f / ratio),
                    makeupDb / 20.0f * log2f(10.0f),
                    1.0f - expf(-BLOCK_SECONDS / tau), true);
    return s;
}

/* Process the enabled channels of buf "in place" through a scratch input copy. */
static void process(float buf[][N], const sDbx160* s, sDbx160State* st, int count) {
    int channels[8];
    float in[8][N];
    assert(count <= 8);
    memcpy(in, buf, (size_t)count * sizeof(buf[0]));
    dbx160ProcessBatch(in, buf, s, st, channels, dbx160EnabledChannels(s, count, channels));
}

static void fill(float block[N], float amplitude) {
    for (int i = 0; i < N; i++) block[i] = (i & 1) ? -amplitude : amplitude; /* RMS = amplitude */
}

static float db(float x) { return 20.0f * log10f(x); }

/* Run blocks of a constant-RMS signal; returns the gain of the last sample. */
static float run(sDbx160* s, sDbx160State* st, float amplitude, int blocks) {
    float buf[1][N];
    for (int b = 0; b < blocks; b++) {
        fill(buf[0], amplitude);
        process(buf, s, st, 1);
    }
    return amplitude > 0.0f ? fabsf(buf[0][N - 1]) / amplitude : st->gain;
}

static void test_static_curve(void) {
    struct { float in, thr, ratio, makeup, outGainDb; } c[] = {
        {1.0f, -20.0f, 4.0f, 0.0f, -15.0f},        /* 20 dB over, 4:1 */
        {1.0f, -20.0f, 4.0f, 3.0f, -12.0f},        /* plus output gain */
        {0.01f, -20.0f, 4.0f, 3.0f, 3.0f},         /* 20 dB under: only output gain */
        {0.5f, -26.0206f, INFINITY, 0.0f, -20.0f}, /* inf:1 holds output at threshold */
        {1.0f, -10.0f, 2.0f, 0.0f, -5.0f},
    };
    for (unsigned i = 0; i < sizeof(c) / sizeof(c[0]); i++) {
        sDbx160 s = make(c[i].thr, c[i].ratio, c[i].makeup);
        sDbx160State st = {0.0f, 1.0f};
        float g = run(&s, &st, c[i].in, (int)(2.0f / BLOCK_SECONDS));
        assert(fabsf(db(g) - c[i].outGainDb) < 0.02f);
    }
}

/* Gain reduction recovers at the documented constant rate of 120 dB/s. */
static void test_release_rate(void) {
    sDbx160 s = make(-40.0f, INFINITY, 0.0f);
    sDbx160State st = {0.0f, 1.0f};
    run(&s, &st, 1.0f, (int)(1.0f / BLOCK_SECONDS)); /* 40 dB of gain reduction */
    float g0 = run(&s, &st, 0.0f, (int)(0.05f / BLOCK_SECONDS));
    float g1 = run(&s, &st, 0.0f, (int)(0.1f / BLOCK_SECONDS));
    float rate = (db(g1) - db(g0)) / 0.1f;
    assert(fabsf(rate - 120.0f) < 2.0f);
}

/* Attack is program dependent: faster for larger overshoot. From silence the
 * mean square follows P * (1 - exp(-t / tau)), so 63 % of the final gain
 * reduction is reached at tau * ln(P / (P - 10^(0.632 * over / 10))):
 * about 20 / 7.7 / 3.3 ms for 10 / 20 / 30 dB over threshold (datasheet:
 * 15 / 5 / 3 ms). */
static float attack_ms(float overDb) {
    sDbx160 s = make(-overDb, INFINITY, 0.0f);
    sDbx160State st = {0.0f, 1.0f};
    for (int b = 1; b < 1000; b++) {
        if (-db(run(&s, &st, 1.0f, 1)) >= 0.632f * overDb) return b * BLOCK_SECONDS * 1000.0f;
    }
    return 1e9f;
}

static void test_attack_program_dependent(void) {
    float tauMs = 10.0f / logf(10.0f) / 120.0f * 1000.0f;
    for (float over = 10.0f; over <= 30.0f; over += 10.0f) {
        float p = powf(10.0f, over / 10.0f);
        float expected = tauMs * logf(p / (p - powf(10.0f, 0.632f * over / 10.0f)));
        float actual = attack_ms(over);
        /* block quantisation plus the one block decision delay */
        assert(actual >= expected && actual <= expected + 2.0f * BLOCK_SECONDS * 1000.0f);
    }
}

/* Channels are independent; a disabled channel is left untouched. */
static void test_independent_and_enable(void) {
    float buf[3][N], ref[3][N];
    sDbx160 s[3] = {make(-20.0f, 4.0f, 0.0f), make(-20.0f, 4.0f, 0.0f), make(-20.0f, 4.0f, 0.0f)};
    dbx160Configure(&s[2], 0.0f, 0.5f, 0.0f, 0.5f, false);
    sDbx160State st[3];
    for (int c = 0; c < 3; c++) st[c] = (sDbx160State){0.0f, 1.0f};

    for (int b = 0; b < 3000; b++) {
        fill(buf[0], 1.0f);
        fill(buf[1], 0.001f);
        fill(buf[2], 1.0f);
        memcpy(ref, buf, sizeof(buf));
        process(buf, s, st, 3);
    }
    assert(fabsf(db(buf[0][N - 1] / ref[0][N - 1]) + 15.0f) < 0.02f);
    assert(fabsf(db(buf[1][N - 1] / ref[1][N - 1])) < 0.01f); /* not pulled down by channel 0 */
    assert(memcmp(buf[2], ref[2], sizeof(buf[2])) == 0);
    assert(st[2].level == 0.0f && st[2].gain == 1.0f);
    dbx160ProcessBatch(NULL, NULL, NULL, NULL, NULL, 0);
}

/* Below the threshold at 0 dB output gain the samples pass bit-exact. */
static void test_unity_passthrough(void) {
    sDbx160 s = make(-20.0f, 4.0f, 0.0f);
    sDbx160State st = {0.0f, 1.0f};
    float buf[1][N], ref[1][N];
    for (int b = 0; b < 100; b++) {
        for (int i = 0; i < N; i++) buf[0][i] = 0.01f * sinf((float)(b * N + i) * 0.1f);
        memcpy(ref, buf, sizeof(buf));
        process(buf, &s, &st, 1);
        assert(memcmp(buf, ref, sizeof(buf)) == 0);
    }
}

/* X32 sample scale (+-2^31) only shifts the threshold by log2(2^62). */
static void test_input_scale(void) {
    sDbx160 s = make(-20.0f + 62.0f * 10.0f * log10f(2.0f), 4.0f, 0.0f);
    sDbx160State st = {0.0f, 1.0f};
    float g = run(&s, &st, ldexpf(1.0f, 31), 6000);
    assert(fabsf(db(g) + 15.0f) < 0.02f);
}

/* DSP1 order: the stock batch skips 160 channels and the 160 batch writes their
 * pre-fader rows from post-EQ. Channel 0 is in 160 mode, channel 1 has no
 * compressor (stock copy). Pre-fader must equal the 160-processed post-EQ input
 * in every gain branch (ramp, steady, unity) and post-EQ must stay unprocessed. */
static void test_post_eq_to_pre_fader(void) {
    float postEq[2][N], ref[2][N], preFader[2][N], expected[1][N];
    sCompressor stock[2] = {{0}};
    sCompressorState stockState[2] = {{1.0f, 0}, {1.0f, 0}};
    const unsigned char modes[2] = {COMPRESSOR_MODE_SKIP, COMPRESSOR_MODE_BYPASS};
    sDbx160 s[2] = {make(-20.0f, 4.0f, 0.0f), make(-20.0f, 4.0f, 0.0f)};
    dbx160Configure(&s[1], 0.0f, 0.5f, 0.0f, 0.5f, false);
    sDbx160State st[2] = {{0.0f, 1.0f}, {0.0f, 1.0f}}, refState = {0.0f, 1.0f};
    int channels[2];
    int count = dbx160EnabledChannels(s, 2, channels);
    assert(count == 1 && channels[0] == 0);
    int ramp = 0, steady = 0, unity = 0;

    for (int b = 0; b < 6000; b++) {
        float amp = (b / 1000) % 2 ? 1.0f : 0.001f; /* compress, then release */
        for (int i = 0; i < N; i++) {
            postEq[0][i] = amp * sinf((float)(b * N + i) * 0.37f);
            postEq[1][i] = 0.5f * cosf((float)(b * N + i) * 0.11f);
            preFader[0][i] = preFader[1][i] = 37.0f; /* stale pre-fader data */
        }
        memcpy(ref, postEq, sizeof(postEq));
        float before = st[0].gain;

        compressorProcessBatch(postEq, preFader, stock, stockState, modes, 2, 1.0f);
        dbx160ProcessBatch(postEq, preFader, s, st, channels, count);

        /* reference: the documented static curve of the sensed level, ramped */
        float level = refState.level, over = 10.0f * log10f(level) + 20.0f;
        float next = over > 0.0f ? powf(10.0f, -0.75f * over / 20.0f) : 1.0f;
        for (int i = 0; i < N; i++) {
            expected[0][i] = ref[0][i] * (refState.gain + (next - refState.gain) * (float)(i + 1) / N);
        }
        float acc = 0.0f;
        for (int i = 0; i < N; i++) acc += ref[0][i] * ref[0][i];
        refState.level += s[0].detectorInput * N * (acc / N - refState.level);
        refState.gain = next;

        assert(memcmp(postEq, ref, sizeof(postEq)) == 0);
        assert(memcmp(preFader[1], ref[1], sizeof(ref[1])) == 0);
        for (int i = 0; i < N; i++) {
            assert(fabsf(preFader[0][i] - expected[0][i]) <= 1e-3f * fabsf(ref[0][i]) + 1e-12f);
        }
        if (st[0].gain != before) ramp++;
        else if (before != 1.0f) steady++;
        else {
            unity++;
            assert(memcmp(preFader[0], ref[0], sizeof(ref[0])) == 0);
        }
    }
    assert(ramp > 0 && steady > 0 && unity > 0);
}

/* The per-channel selection from the 'c' command, as DSP1 applies it. */
static void test_select(void) {
    sDbx160 s[2] = {make(-20.0f, 4.0f, 0.0f), make(-20.0f, 4.0f, 0.0f)};
    sDbx160State st[2] = {{0.0f, 1.0f}, {0.0f, 1.0f}};
    int channels[2];

    /* only exactly 1 selects the 160, any other value (also NaN) the stock one */
    assert(compressorModelFromValue(1.0f) == COMPRESSOR_MODEL_DBX160);
    assert(compressorModelFromValue(0.0f) == COMPRESSOR_MODEL_STOCK);
    assert(compressorModelFromValue(2.0f) == COMPRESSOR_MODEL_STOCK);
    assert(compressorModelFromValue(-1.0f) == COMPRESSOR_MODEL_STOCK);
    assert(compressorModelFromValue(NAN) == COMPRESSOR_MODEL_STOCK);

    /* off: neither runs, whatever the model */
    assert(dbx160Select(&s[0], &st[0], false, COMPRESSOR_MODEL_DBX160) == COMPRESSOR_MODE_BYPASS);
    assert(dbx160Select(&s[1], &st[1], false, COMPRESSOR_MODEL_STOCK) == COMPRESSOR_MODE_BYPASS);
    assert(dbx160EnabledChannels(s, 2, channels) == 0);

    /* off -> 160 drops the state left from when it last compressed */
    st[0] = (sDbx160State){1e15f, 0.1f};
    assert(dbx160Select(&s[0], &st[0], true, COMPRESSOR_MODEL_DBX160) == COMPRESSOR_MODE_SKIP);
    assert(st[0].level == 0.0f && st[0].gain == 1.0f);
    assert(dbx160EnabledChannels(s, 2, channels) == 1 && channels[0] == 0);

    /* resending the selection of a running 160 channel keeps its state */
    st[0] = (sDbx160State){1e15f, 0.1f};
    assert(dbx160Select(&s[0], &st[0], true, COMPRESSOR_MODEL_DBX160) == COMPRESSOR_MODE_SKIP);
    assert(st[0].level == 1e15f && st[0].gain == 0.1f);

    /* 160 -> stock, then stock -> 160 restarts the 160 state */
    assert(dbx160Select(&s[0], &st[0], true, COMPRESSOR_MODEL_STOCK) == COMPRESSOR_MODE_PROCESS);
    assert(dbx160EnabledChannels(s, 2, channels) == 0);
    assert(dbx160Select(&s[0], &st[0], true, COMPRESSOR_MODEL_DBX160) == COMPRESSOR_MODE_SKIP);
    assert(st[0].level == 0.0f && st[0].gain == 1.0f);

    /* channels are selected independently */
    assert(dbx160Select(&s[1], &st[1], true, COMPRESSOR_MODEL_STOCK) == COMPRESSOR_MODE_PROCESS);
    assert(dbx160EnabledChannels(s, 2, channels) == 1 && channels[0] == 0);
    assert(dbx160Select(&s[1], &st[1], true, COMPRESSOR_MODEL_DBX160) == COMPRESSOR_MODE_SKIP);
    assert(dbx160EnabledChannels(s, 2, channels) == 2 && channels[1] == 1);
}

int main(void) {
    test_select();
    test_static_curve();
    test_release_rate();
    test_attack_program_dependent();
    test_independent_and_enable();
    test_input_scale();
    test_unity_passthrough();
    test_post_eq_to_pre_fader();
    puts("dbx160 tests passed");
    return 0;
}
