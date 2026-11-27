/* SPDX-License-Identifier: GPL-3.0-only */
#ifndef OPENAUDIODSP_GATE_H
#define OPENAUDIODSP_GATE_H

#include <stdbool.h>

#define OPENAUDIODSP_GATE_BLOCK_SAMPLES 16

/* value_detector; any other nonzero value senses the mean square. */
#define OPENAUDIODSP_GATE_OFF 0
#define OPENAUDIODSP_GATE_RMS 1
#define OPENAUDIODSP_GATE_PEAK 2

/* value_type: which algorithm the settings describe; also the SPI index byte. */
#define OPENAUDIODSP_GATE_TYPE_STOCK 0
#define OPENAUDIODSP_GATE_TYPE_PSE 1

#ifdef __cplusplus
extern "C" {
#endif

/* One kernel for the channel gate slot: the stock gate and the primary source
 * expander (PSE, a clean-room implementation of the publicly documented
 * behaviour of a "primary source enhancer") differ only in their settings.
 *
 * Each block the detector senses the current block in the squared sample scale:
 * RMS mode the mean of x^2 smoothed as level = ms + decay * (level - ms), peak
 * mode the block maximum of x^2 with level = max(decay * level, peak). While
 * level >= threshold_sq the gain moves to unity, otherwise to floor. The gain
 * follows its target per sample with the attack or release coefficient; after
 * opening it holds for hold_ticks blocks before releasing.
 *
 * Comparing squared levels replaces the former sqrtf(): the stock gate decides
 * as before except for levels within about one float ulp of the threshold.
 * A non-finite detector level is reset to 0, so NaN/Inf input cannot latch.
 *
 * Stock gate: RMS, decay 0, floor 0. PSE: RMS or peak, floor = depth, block-rate
 * decay, hold 0. Coefficients and decay must be in [0, 1], hold_ticks >= 0. */
typedef struct {
    int value_detector;
    float value_threshold_sq;
    float value_floor;
    float value_coeff_attack;
    int value_hold_ticks;
    float value_coeff_release;
    float value_detector_decay;
    unsigned char value_type;     /* OPENAUDIODSP_GATE_TYPE_*; the kernel itself does not read it */
} sGate;

typedef struct {
    float envelope;  /* current linear gain */
    float level;     /* detector level, squared sample scale */
    int holdTimer;
} sGateState;

/* Process contiguous channels in place; channelCount must be nonnegative.
 * Caller owns independent settings/state per channel, disjoint from samples.
 * Disabled channels preserve both samples and state; settings are read-only.
 * Initialize states before use; this function neither allocates nor resets them.
 * Zero channels accesses no pointers. Initial envelopes must be in [0, 1]. */
void gateProcessBatch(float samples[][OPENAUDIODSP_GATE_BLOCK_SAMPLES],
                      const sGate settings[], sGateState states[], int channelCount);

#ifdef __cplusplus
}
#endif

#endif
