/* SPDX-License-Identifier: GPL-3.0-only
 * Gate arithmetic extracted from OpenX32, Copyright 2025 OpenMixerProject.
 * Primary source expander mode, Copyright 2026 OpenMixerProject; clean-room
 * implementation based only on published specifications, see gate.h.
 */
#include "openaudiodsp/gate.h"

#include <math.h>

#pragma optimize_for_speed

void gateProcessBatch(float samples[][OPENAUDIODSP_GATE_BLOCK_SAMPLES],
                      const sGate settings[], sGateState states[], int channelCount) {
    for (int channel = 0; channel < channelCount; channel++) {
        const sGate* set = &settings[channel];
        int detector = set->value_detector;
        if (detector == OPENAUDIODSP_GATE_OFF) {
            continue;
        }

        float* restrict src_dst = samples[channel];
        sGateState* state = &states[channel];
        float decay = set->value_detector_decay;
        float level = state->level;
        float sum = 0.0f;
        float peak = 0.0f;

        if (detector == OPENAUDIODSP_GATE_PEAK) {
            #pragma no_alias
            #pragma vector_for
            #pragma loop_count(OPENAUDIODSP_GATE_BLOCK_SAMPLES, OPENAUDIODSP_GATE_BLOCK_SAMPLES, OPENAUDIODSP_GATE_BLOCK_SAMPLES)
            for (int sample = 0; sample < OPENAUDIODSP_GATE_BLOCK_SAMPLES; sample++) {
                peak = fmaxf(peak, src_dst[sample] * src_dst[sample]);
            }
            level *= decay;
            level = fmaxf(level, peak);
        } else {
            #pragma no_alias
            #pragma vector_for
            #pragma loop_count(OPENAUDIODSP_GATE_BLOCK_SAMPLES, OPENAUDIODSP_GATE_BLOCK_SAMPLES, OPENAUDIODSP_GATE_BLOCK_SAMPLES)
            for (int sample = 0; sample < OPENAUDIODSP_GATE_BLOCK_SAMPLES; sample++) {
                sum += src_dst[sample] * src_dst[sample];
            }
            float meanSquare = sum * (1.0f / OPENAUDIODSP_GATE_BLOCK_SAMPLES);
            /* decay 0 (stock gate) yields exactly the block mean square */
            level = meanSquare + decay * (level - meanSquare);
        }
        /* NaN or Inf input must not latch the detector state; recover next block. */
        if (!(level < 3.0e38f)) {
            level = 0.0f;
        }
        state->level = level;

        float env = state->envelope;
        int holdTimer = state->holdTimer;
        float target = (level >= set->value_threshold_sq) ? 1.0f : set->value_floor;
        float coeff = 0.0f;

        if (target > env) {
            coeff = set->value_coeff_attack;
            holdTimer = set->value_hold_ticks;
        } else {
            if (holdTimer > 0) {
                holdTimer--;
            } else {
                coeff = set->value_coeff_release;
            }
        }

        state->holdTimer = holdTimer;

        float a1 = 1.0f - coeff;
        float b0 = coeff * target;

        #pragma no_alias
        #pragma loop_count(OPENAUDIODSP_GATE_BLOCK_SAMPLES, OPENAUDIODSP_GATE_BLOCK_SAMPLES, OPENAUDIODSP_GATE_BLOCK_SAMPLES)
        for (int sample = 0; sample < OPENAUDIODSP_GATE_BLOCK_SAMPLES; sample++) {
            env = (env * a1) + b0;
            src_dst[sample] *= env;
        }

        state->envelope = env;
    }
}
