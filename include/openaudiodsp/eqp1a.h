/* SPDX-License-Identifier: GPL-3.0-only */
#ifndef OPENAUDIODSP_EQP1A_H
#define OPENAUDIODSP_EQP1A_H

#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Clean-room program equalizer (EQP-1A) as a channel EQ. The control side
 * designs the curves in double (FxMath::fxCalcPultecChannelCoefficients in
 * OpenMixerControl) and sends the
 * per-sample coefficients below, with g the trapezoidal integrator gain of
 * each section. The DSP runs, in this order:
 *   LF boost   trapezoidal SVF low shelf x + mixLow * low + mixBand * band;
 *              its poles sit close to DC, where direct-form float32
 *              coefficients miss the shelf gain by up to 0.17 dB
 *   LF atten   trapezoidal one-pole shelf, written as direct * x + high * t
 *   HF boost   transposed direct form of x + mix * bandpass
 *   HF atten   trapezoidal one-pole shelf x + mix * t
 *   amplifier  y = post * (u - u^3 / 3), u = clip(drive * x, +-1), post = 1 / drive
 * t = x - z is the one-pole's high-pass input. A section that is the identity
 * is skipped, so its output is bit-exact. */
enum {
    EQP1A_LF_A1,       /* 2 / (1 + g (g + k)) */
    EQP1A_LF_A2,       /* g / (1 + g (g + k)) */
    EQP1A_LF_G2,       /* 2 g */
    EQP1A_LF_MIX_LOW,  /* gain - 1; 0 = identity */
    EQP1A_LF_MIX_BAND, /* k (sqrt(gain) - 1) + g (gain - 1) */
    EQP1A_LA_G2,       /* 2 g / (1 + g) */
    EQP1A_LA_DIRECT,   /* DC gain */
    EQP1A_LA_HIGH,     /* (1 - DC gain) / (1 + g); 0 = identity */
    EQP1A_HF_A1,       /* denominator 1 + a1/z + a2/z^2 */
    EQP1A_HF_A2,
    EQP1A_HF_MIX,      /* gain of the bandpass (1 - 1/z^2) / denominator; 0 = identity */
    EQP1A_HA_G2,       /* 2 g / (1 + g) */
    EQP1A_HA_MIX,      /* (HF gain - 1) / (1 + g); 0 = identity */
    EQP1A_DRIVE,       /* amplifier pre-scale for the sample scale; 0 = off */
    EQP1A_COEFFS
};

#define EQP1A_GLIDE_BLOCKS 32 /* parameter glide: 10.7 ms at 48 kHz */

/* Caller-owned storage; treat its contents as private. One instance per channel.
 * The glide keeps target and step only: with r blocks left a block uses target - r step. */
typedef struct {
    float target[EQP1A_COEFFS], step[EQP1A_COEFFS];
    float lfZ1, lfZ2, laZ, hfZ1, hfZ2, haZ; /* lfZ1 is half the SVF's z1 */
    float post;      /* 1 / target drive, 0 without amplifier */
    unsigned active; /* sections that run, one bit each in processing order */
    unsigned ramp;   /* glide blocks left */
} Eqp1a;

/* Returns false and leaves eq unchanged for non-finite or unstable coefficients.
 * With glide, the coefficients move linearly from the current ones over
 * EQP1A_GLIDE_BLOCKS blocks, and the amplifier drive does too while it stays on;
 * switching the amplifier on or off is immediate, its small-signal gain is unity.
 * Without glide the coefficients apply at once and the history is cleared.
 * Serialize with processing. */
bool eqp1aConfigure(Eqp1a *eq, const float coeffs[EQP1A_COEFFS], bool glide);

/* Process one mono float buffer in place; one call per block advances the glide. */
void eqp1aProcess(Eqp1a *eq, float samples[], size_t count);

#ifdef __cplusplus
}
#endif

#endif
