/* SPDX-License-Identifier: GPL-3.0-only */
#ifndef OPENAUDIODSP_DBX160_H
#define OPENAUDIODSP_DBX160_H

#include <stdbool.h>

#define OPENAUDIODSP_DBX160_BLOCK_SAMPLES 16

#ifdef __cplusplus
extern "C" {
#endif

/* "160" compressor mode: an open, clean-room functional model of the publicly
 * documented behaviour of the dbx 160 feed-forward compressor/limiter (dbx is
 * a trademark of Harman International; this project is not affiliated with
 * or endorsed by Harman, and the name only describes the modelled behaviour):
 *  - true RMS level detection,
 *  - hard knee, threshold and ratio (1:1 .. inf:1, up to -1:1),
 *  - output gain,
 *  - no attack or release controls: one RMS integrator yields the documented
 *    program-dependent timing, release at a constant rate of about 120 dB/s and
 *    an attack that gets faster the further the signal exceeds the threshold
 *    (datasheet: about 15/5/3 ms for 10/20/30 dB over threshold; this model
 *    gives about 20/7.7/3.3 ms from silence to 63 % of the final reduction),
 *
 * The control owner sets the detector coefficient as
 * 1 - exp(-blockPeriod / tau) with tau = 4.343 / 120 s (36.2 ms), which gives
 * exactly a 120 dB/s release of the sensed level.
 *
 * All levels are in log2 of the mean square, so the DSP needs no dB
 * conversion: thresholdLog2 = log2(threshold amplitude^2) in the input sample
 * scale, slope = (1 - 1/ratio) / 2 (0 for 1:1, 0.5 for inf:1, 1 for -1:1),
 * makeupLog2 = log2(linear output gain).
 *
 * Fill this struct only with dbx160Configure; the kernel reads the derived
 * fields, which are computed once per parameter change, not per block. */
typedef struct {
    bool value_enable;
    float value_slope;
    float value_makeupLog2;
    float thresholdLevel;         /* mean square at the threshold */
    float makeupLinear;
    float kneeLog2;               /* makeupLog2 + slope * thresholdLog2 */
    float detectorDecay;          /* 1 - coeff */
    float detectorInput;          /* coeff / BLOCK_SAMPLES */
} sDbx160;

typedef struct {
    float level;                  /* mean square, input sample scale */
    float gain;                   /* current linear gain incl. output gain */
} sDbx160State;

/* Store the 5 control values (SPI 'c'/'d') and derive the kernel values.
 * thresholdLog2 and makeupLog2 must be in [-126, 127], slope in [0, 1] and
 * coeffDetector in [0, 1]. */
void dbx160Configure(sDbx160* settings, float thresholdLog2, float slope,
                     float makeupLog2, float coeffDetector, bool enable);

/* Write the indices of the enabled channels to channels[] (room for
 * channelCount entries) and return how many there are. Call it after every
 * configuration change; the batch then costs nothing for disabled channels. */
int dbx160EnabledChannels(const sDbx160 settings[], int channelCount, int channels[]);

/* Apply the compressor selection of one channel (on/off and model ID,
 * COMPRESSOR_MODEL_*): enables the "160" mode when on with model DBX160 and
 * returns the stock batch mode (COMPRESSOR_MODE_*): SKIP for a "160" channel,
 * PROCESS when on with model STOCK, BYPASS otherwise. When the "160" mode
 * turns on, its state restarts at level 0 and unity gain, so a channel never
 * resumes with the gain reduction it had when it was switched off.
 * Rebuild the channel list with dbx160EnabledChannels afterwards. */
unsigned char dbx160Select(sDbx160* settings, sDbx160State* state, bool on,
                           unsigned char model);

/* Process the listed channels, each one independently (mono): read input
 * (post-EQ tap), write output (pre-fader tap). The two must be disjoint; the
 * stock compressor batch does not copy these channels (COMPRESSOR_MODE_SKIP),
 * so this batch writes every sample of every listed output row. Rows and state
 * of channels not listed are left untouched. Initialize states with level 0
 * and gain 1. Sample rows must be double-word aligned in internal memory (SIMD
 * on SHARC), as on the DSP1 input channel path this mode is built for (the 40
 * full-featured channels).
 * The gain is computed once per block from the level sensed up to the previous
 * block (333 us at 48 kHz, an order of magnitude below the fastest attack) and
 * ramps linearly across the block, so a single pass senses and applies gain.
 * listedCount must be nonnegative; zero accesses no pointers. */
void dbx160ProcessBatch(float input[][OPENAUDIODSP_DBX160_BLOCK_SAMPLES],
                        float output[][OPENAUDIODSP_DBX160_BLOCK_SAMPLES],
                        const sDbx160 settings[], sDbx160State states[],
                        const int channels[], int listedCount);

#ifdef __cplusplus
}
#endif

#endif
