/* SPDX-License-Identifier: GPL-3.0-only */
#ifndef OPENAUDIODSP_EQ1084_H
#define OPENAUDIODSP_EQ1084_H

#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    EQ1084_DIRECT, /* Unity input gain */
    EQ1084_LINE,
    EQ1084_MIC,
    EQ1084_INPUT_OFF
} Eq1084Input;

typedef struct {
    bool eqEnabled;
    bool invertPolarity;
    bool highQ;
    Eq1084Input input;
    int inputGainDb;      /* Line: -10..20; mic: 20..80; steps of 5 dB. */
    unsigned highPassHz; /* Off (0), 45, 70, 160, 360 */
    unsigned lowPassHz;  /* Off (0), 6000, 8000, 10000, 14000, 18000 */
    unsigned lowHz;      /* Off (0), 35, 60, 110, 220 */
    unsigned midHz;      /* Off (0), 360, 700, 1600, 3200, 4800, 7200 */
    unsigned highHz;     /* Off (0), 10000, 12000, 16000 */
    float lowDb, midDb, highDb;
    bool analogEnabled;  /* Output-stage model; a full-scale sine is +24 dBu. */
} Eq1084Settings;

/* Caller-owned storage; treat its contents as private. One instance per channel. */
typedef struct {
    struct { float g, z; } poles[2]; /* High pass, low pass */
    struct { float g, a1, a2, mixInput, mixBand, mixLow, z1, z2; } biquads[5];
    unsigned stages; /* Active filters, one bit per biquads[] entry, plus mute */
    float gain, analogOutScale;
#ifdef EQ1084_EXPERIMENTAL_ANTIALIAS
    /* Prototype ABI: define the flag consistently for the entire build. */
    struct { float input[8], residual[8]; unsigned next; } antialias;
#endif
} Eq1084;

/* Call before processing, outside the audio callback (44100..96000 Hz).
 * Returns false and leaves eq unchanged for invalid rates, modes, frequency
 * positions or non-finite EQ gains. Finite EQ gains are clamped to ±16 dB for
 * shelves and ±12 dB (normal) or ±18 dB (Hi-Q) for the mid. Success starts
 * with zero history. Serialize with processing. */
bool eq1084Configure(Eq1084 *eq, const Eq1084Settings *settings, float sampleRate);

/* Configure for samples where a full-scale peak is fullScale rather than 1.
 * Scaling is folded into the analog stage, without an extra buffer pass. */
bool eq1084ConfigureScaled(Eq1084 *eq, const Eq1084Settings *settings, float sampleRate, float fullScale);

/* Update an initialized instance, keeping history for stages active on both
 * sides of the edit. Use fresh configuration after a sample-rate change. */
bool eq1084ReconfigureScaled(Eq1084 *eq, const Eq1084Settings *settings, float sampleRate, float fullScale);

/* Clear history without changing settings. */
void eq1084Reset(Eq1084 *eq);

/* Process one mono float buffer in place. No allocation or buffering latency.
 * A zero-initialized instance passes samples through. EQ bypass removes the
 * filters, not gain, optional saturation or polarity. The experimental
 * anti-alias build delays the signal by seven samples when Analog is on. */
void eq1084Process(Eq1084 *eq, float samples[], size_t count);

#ifdef __cplusplus
}
#endif

#endif
