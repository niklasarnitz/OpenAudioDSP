/* SPDX-License-Identifier: GPL-3.0-only */
#include "openaudiodsp/gate.h"

#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#define N OPENAUDIODSP_GATE_BLOCK_SAMPLES
#define STOCK OPENAUDIODSP_GATE_TYPE_STOCK
#define PSE OPENAUDIODSP_GATE_TYPE_PSE
#define RMS OPENAUDIODSP_GATE_RMS
#define PEAK OPENAUDIODSP_GATE_PEAK
#define OFF OPENAUDIODSP_GATE_OFF

static void fill(float block[N], float value) {
    for (int i = 0; i < N; i++) {
        block[i] = value;
    }
}

static void assert_near(float actual, float expected) {
    assert(fabsf(actual - expected) <= 1e-6f * (1.0f + fabsf(expected)));
}

/* Stock gate settings: mean square, no detector smoothing, floor 0. */
static void test_rms_bypass_and_ranges(void) {
    float samples[5][N];
    float original[5][N];
    sGate settings[5] = {
        {RMS, 0.01f, 0.0f, 1.0f, 0, 1.0f, 0.0f, STOCK},
        {RMS, 0.36f, 0.0f, 1.0f, 0, 1.0f, 0.0f, STOCK},
        {RMS, 0.64f, 0.0f, 1.0f, 0, 1.0f, 0.0f, STOCK},
        {OFF, 0.01f, 0.0f, 1.0f, 0, 1.0f, 0.0f, STOCK},
        {RMS, 0.01f, 0.0f, 1.0f, 0, 1.0f, 0.0f, STOCK}
    };
    sGate originalSettings[5];
    sGateState states[5] = {{0.25f, 0.5f, 4}, {0.0f, 0.75f, 0}, {1.0f, 0.75f, 0},
                            {0.75f, 0.125f, 3}, {0.5f, 0.0f, 5}};

    for (int channel = 0; channel < 5; channel++) {
        for (int sample = 0; sample < N; sample++) {
            /* Mean square 0.5: RMS sqrt(0.5), distinct from mean (0.5) and peak (1). */
            samples[channel][sample] = sample < 8 ? 1.0f : 0.0f;
        }
    }
    memcpy(original, samples, sizeof(samples));
    memcpy(originalSettings, settings, sizeof(settings));

    gateProcessBatch(&samples[1], &settings[1], &states[1], 3);
    assert(memcmp(originalSettings, settings, sizeof(settings)) == 0);
    for (int sample = 0; sample < N; sample++) {
        assert(samples[0][sample] == original[0][sample]);
        assert(samples[1][sample] == original[1][sample]);
        assert(samples[2][sample] == 0.0f);
        assert(samples[3][sample] == original[3][sample]);
        assert(samples[4][sample] == original[4][sample]);
    }
    assert(states[0].envelope == 0.25f && states[0].level == 0.5f && states[0].holdTimer == 4);
    /* Decay 0 replaces the previous level with this block's mean square exactly. */
    assert(states[1].envelope == 1.0f && states[1].level == 0.5f && states[1].holdTimer == 0);
    assert(states[2].envelope == 0.0f && states[2].level == 0.5f && states[2].holdTimer == 0);
    assert(states[3].envelope == 0.75f && states[3].level == 0.125f && states[3].holdTimer == 3);
    assert(states[4].envelope == 0.5f && states[4].level == 0.0f && states[4].holdTimer == 5);

    /* Exact threshold equality opens the gate, including at zero hold time. */
    settings[2].value_threshold_sq = 0.25f;
    fill(samples[2], 0.5f);
    gateProcessBatch(&samples[2], &settings[2], &states[2], 1);
    for (int sample = 0; sample < N; sample++) {
        assert(samples[2][sample] == 0.5f);
    }

    gateProcessBatch(NULL, NULL, NULL, 0);
}

static void test_attack_hold_release(void) {
    float samples[1][N];
    sGate settings = {RMS, 0.25f, 0.0f, 0.5f, 2, 0.75f, 0.0f, STOCK};
    sGateState state = {0.0f, 0.0f, 0};

    for (int sample = 0; sample < N; sample++) {
        samples[0][sample] = sample % 2 ? -1.0f : 1.0f;
    }
    gateProcessBatch(samples, &settings, &state, 1);
    for (int sample = 0; sample < N; sample++) {
        /* Closed-form step response, independently of the implementation loop. */
        float envelope = 1.0f - ldexpf(1.0f, -(sample + 1));
        assert(samples[0][sample] == (sample % 2 ? -envelope : envelope));
    }
    float heldEnvelope = 1.0f - ldexpf(1.0f, -16);
    assert(state.envelope == heldEnvelope && state.holdTimer == 2);

    for (int block = 0; block < 3; block++) {
        fill(samples[0], 0.25f);
        gateProcessBatch(samples, &settings, &state, 1);
        for (int sample = 0; sample < N; sample++) {
            float envelope = block < 2 ? heldEnvelope : ldexpf(heldEnvelope, -2 * (sample + 1));
            assert(samples[0][sample] == 0.25f * envelope);
        }
        assert(state.holdTimer == (block == 0 ? 1 : 0));
    }
    assert(state.envelope == ldexpf(heldEnvelope, -32));

    /* Reopening reloads the hold timer and uses current control values. */
    settings.value_coeff_attack = 1.0f;
    settings.value_hold_ticks = 4;
    fill(samples[0], -1.0f);
    gateProcessBatch(samples, &settings, &state, 1);
    assert(state.envelope == 1.0f && state.holdTimer == 4);
    for (int sample = 0; sample < N; sample++) {
        assert(samples[0][sample] == -1.0f);
    }
}

/* PSE: a single spike per block opens peak sensing, RMS sensing stays at depth. */
static void test_pse_rms_versus_peak(void) {
    float samples[3][N];
    sGate settings[3] = {
        {RMS, 0.25f, 0.1f, 0.5f, 0, 0.75f, 0.0f, PSE},
        {PEAK, 0.25f, 0.1f, 0.5f, 0, 0.75f, 0.0f, PSE},
        {OFF, 0.25f, 0.1f, 0.5f, 0, 0.75f, 0.0f, PSE}
    };
    sGateState states[3] = {{0.1f, 0.0f, 0}, {0.1f, 0.0f, 0}, {0.1f, 0.0f, 0}};

    for (int ch = 0; ch < 3; ch++) {
        fill(samples[ch], 0.0f);
        samples[ch][0] = 0.5f;
        samples[ch][9] = -1.0f; /* mean square 1.25/16, peak square 1 */
    }
    gateProcessBatch(samples, settings, states, 3);
    assert_near(states[0].level, 1.25f / N);
    assert(states[1].level == 1.0f);
    assert(states[2].level == 0.0f && states[2].envelope == 0.1f);
    assert(samples[2][0] == 0.5f && samples[2][9] == -1.0f);

    /* RMS stays at the depth floor; peak opens in the same block it senses. */
    assert_near(samples[0][0], 0.5f * 0.1f);
    assert_near(samples[0][9], -0.1f);
    assert_near(samples[1][0], 0.5f * (1.0f - 0.9f * 0.5f));
    assert_near(samples[1][9], -(1.0f - 0.9f * ldexpf(1.0f, -10)));
    assert_near(states[0].envelope, 0.1f);
    assert_near(states[1].envelope, 1.0f - 0.9f * ldexpf(1.0f, -16));
}

/* PSE: below threshold the gain falls to depth with the release coefficient only,
 * and recovers with the attack coefficient as soon as a block reaches threshold. */
static void test_pse_release_to_depth(void) {
    float samples[1][N];
    const float release = 0.03125f;
    const float attack = 0.0625f;
    sGate settings = {RMS, 0.25f, 0.25f, attack, 0, release, 0.0f, PSE};
    sGateState state = {1.0f, 0.0f, 0};

    for (int block = 1; block <= 4; block++) {
        fill(samples[0], 0.01f);
        gateProcessBatch(samples, &settings, &state, 1);
        float expected = 0.25f + 0.75f * powf(1.0f - release, (float)(N * block));
        assert_near(state.envelope, expected);
        assert_near(samples[0][N - 1], 0.01f * expected);
    }

    float before = state.envelope;
    fill(samples[0], 1.0f);
    gateProcessBatch(samples, &settings, &state, 1);
    assert_near(samples[0][0], 1.0f - (1.0f - before) * (1.0f - attack));
    assert_near(state.envelope, 1.0f - (1.0f - before) * powf(1.0f - attack, (float)N));
}

/* PSE detectors: peak rises instantly and decays per block; RMS smooths, so a
 * steady signal above threshold opens only once the averaged level reaches it. */
static void test_pse_detector_decay(void) {
    float samples[1][N];
    /* decay 0.75 != 1 - decay, so a swapped convention fails */
    sGate peak = {PEAK, 0.25f, 1.0f, 1.0f, 0, 1.0f, 0.75f, PSE};
    sGateState state = {1.0f, 1.0f, 0};

    fill(samples[0], 0.0f);
    gateProcessBatch(samples, &peak, &state, 1);
    assert(state.level == 0.75f);
    samples[0][7] = -0.9f;
    gateProcessBatch(samples, &peak, &state, 1);
    assert_near(state.level, 0.81f);

    /* level = ms + decay * (level - ms): 0.25, then 0.4375, then 0.578125 */
    sGate rms = {RMS, 0.5f, 0.0f, 1.0f, 0, 1.0f, 0.75f, PSE};
    state = (sGateState){0.0f, 0.0f, 0};
    fill(samples[0], 1.0f);
    gateProcessBatch(samples, &rms, &state, 1);
    assert(state.level == 0.25f && state.envelope == 0.0f && samples[0][0] == 0.0f);
    fill(samples[0], 1.0f);
    gateProcessBatch(samples, &rms, &state, 1);
    assert(state.level == 0.4375f && state.envelope == 0.0f);
    fill(samples[0], 1.0f);
    gateProcessBatch(samples, &rms, &state, 1);
    assert(state.level == 0.578125f && state.envelope == 1.0f && samples[0][0] == 1.0f);
}

/* One non-finite sample must not keep the gate closed afterwards. */
static void test_nonfinite_input_recovers(void) {
    float samples[1][N];
    const int detectors[2] = {RMS, PEAK};
    for (int d = 0; d < 2; d++) {
        for (int decay = 0; decay < 2; decay++) {
            sGate settings = {detectors[d], 0.25f, 0.0f, 1.0f, 0, 1.0f, decay ? 0.75f : 0.0f, PSE};
            sGateState state = {1.0f, 0.0f, 0};
            fill(samples[0], 1.0f);
            samples[0][3] = (decay ? INFINITY : NAN);
            gateProcessBatch(samples, &settings, &state, 1);
            for (int block = 0; block < 2; block++) {
                fill(samples[0], 1.0f);
                gateProcessBatch(samples, &settings, &state, 1);
            }
            assert(state.envelope == 1.0f && samples[0][N - 1] == 1.0f);
            /* ... and close again on silence, so Inf cannot latch it open either */
            for (int block = 0; block < 8; block++) {
                fill(samples[0], 0.0f);
                gateProcessBatch(samples, &settings, &state, 1);
            }
            assert(state.envelope == 0.0f);
        }
    }
}

int main(void) {
    test_rms_bypass_and_ranges();
    test_attack_hold_release();
    test_pse_rms_versus_peak();
    test_pse_release_to_depth();
    test_pse_detector_decay();
    test_nonfinite_input_recovers();
    puts("Gate batch tests passed");
    return 0;
}
