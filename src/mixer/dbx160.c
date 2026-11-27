/* SPDX-License-Identifier: GPL-3.0-only
 * "160" compressor mode, Copyright 2026 OpenMixerProject.
 * Clean-room implementation based only on published specifications and
 * documented behaviour; see include/openaudiodsp/dbx160.h.
 */
#include "openaudiodsp/dbx160.h"
#include "openaudiodsp/compressor.h"

#include <stdint.h>

#pragma optimize_for_speed

#define N OPENAUDIODSP_DBX160_BLOCK_SAMPLES

/* (i + 1) / N: the gain ramp as gain + delta * ramp[i] has no recurrence, so
 * it runs as SIMD pairs like the steady-gain loop. */
#pragma align 8
static const float ramp[N] = {
    1.0f / N, 2.0f / N, 3.0f / N, 4.0f / N, 5.0f / N, 6.0f / N, 7.0f / N, 8.0f / N,
    9.0f / N, 10.0f / N, 11.0f / N, 12.0f / N, 13.0f / N, 14.0f / N, 15.0f / N, 1.0f};

/* log2 for positive finite floats: exponent bits plus a cubic for the
 * mantissa, max error 0.001 (0.003 dB on a power level). */
static inline float log2_fast(float x) {
    union { float f; uint32_t i; } v = { x };
    float e = (float)(int32_t)((v.i >> 23) & 0xff) - 127.0f;
    v.i = (v.i & 0x007fffffu) | 0x3f800000u;
    float u = v.f - 1.0f;
    return e + u * (1.4208645f + u * (-0.5772507f + u * 0.1563861f));
}

/* 2^x for x in [-126, 127], max relative error 1.4e-4 (0.0012 dB). */
static inline float exp2_fast(float x) {
    if (x < -126.0f) x = -126.0f;
    int32_t n = (int32_t)x;
    if ((float)n > x) n--;
    float f = x - (float)n;
    union { float f; uint32_t i; } v;
    v.f = 1.0f + f * (0.6959285f + f * (0.2249463f + f * 0.0791252f));
    v.i += (uint32_t)n << 23;
    return v.f;
}

void dbx160Configure(sDbx160* s, float thresholdLog2, float slope,
                     float makeupLog2, float coeffDetector, bool enable) {
    s->value_enable = enable;
    s->value_slope = slope;
    s->value_makeupLog2 = makeupLog2;
    s->thresholdLevel = exp2_fast(thresholdLog2);
    /* same approximation as above the knee, so the curve stays continuous */
    s->makeupLinear = exp2_fast(makeupLog2);
    s->kneeLog2 = makeupLog2 + slope * thresholdLog2;
    s->detectorDecay = 1.0f - coeffDetector;
    s->detectorInput = coeffDetector * (1.0f / N);
}

unsigned char dbx160Select(sDbx160* s, sDbx160State* state, bool on,
                           unsigned char model) {
    bool enable = on && (model == COMPRESSOR_MODEL_DBX160);
    if (enable && !s->value_enable) {
        state->level = 0.0f;
        state->gain = 1.0f;
    }
    s->value_enable = enable;
    if (enable) return COMPRESSOR_MODE_SKIP;
    return (on && model == COMPRESSOR_MODEL_STOCK) ? COMPRESSOR_MODE_PROCESS : COMPRESSOR_MODE_BYPASS;
}

int dbx160EnabledChannels(const sDbx160 settings[], int channelCount, int channels[]) {
    int count = 0;
    for (int channel = 0; channel < channelCount; channel++) {
        if (settings[channel].value_enable) channels[count++] = channel;
    }
    return count;
}

void dbx160ProcessBatch(float input[][N], float output[][N],
                        const sDbx160* restrict settings, sDbx160State* restrict states,
                        const int channels[], int listedCount) {
    for (int k = 0; k < listedCount; k++) {
        int channel = channels[k];
        const sDbx160* set = &settings[channel];
        sDbx160State* state = &states[channel];
        float level = state->level;
        float gain = state->gain;

        /* Static curve, hard knee: below the threshold only the output gain,
         * without log/exp; above it 2^(makeup - slope * (log2(level) - thr)). */
        float next = set->makeupLinear;
        if (level > set->thresholdLevel) {
            float g = set->kneeLog2 - set->value_slope * log2_fast(level);
            next = exp2_fast((g < set->value_makeupLog2) ? g : set->value_makeupLog2);
        }

        const float* restrict in = input[channel];
        float* restrict out = output[channel];
        float acc = 0.0f;
        if (next != gain) {
            float delta = next - gain;
            #pragma no_alias
            #pragma vector_for
            #pragma loop_count(N, N, N)
            for (int sample = 0; sample < N; sample++) {
                float x = in[sample];
                acc += x * x;
                out[sample] = x * (gain + delta * ramp[sample]);
            }
        } else if (gain != 1.0f) {
            /* steady gain: one multiply less per sample than the ramp */
            #pragma no_alias
            #pragma vector_for
            #pragma loop_count(N, N, N)
            for (int sample = 0; sample < N; sample++) {
                float x = in[sample];
                acc += x * x;
                out[sample] = x * gain;
            }
        } else {
            /* unity: sense and copy, no multiply */
            #pragma no_alias
            #pragma vector_for
            #pragma loop_count(N, N, N)
            for (int sample = 0; sample < N; sample++) {
                float x = in[sample];
                acc += x * x;
                out[sample] = x;
            }
        }

        /* True RMS integrator: its single time constant gives the documented
         * 120 dB/s release and the level dependent attack. */
        state->level = level * set->detectorDecay + acc * set->detectorInput;
        state->gain = next; /* exact end point, no ramp drift */
    }
}
