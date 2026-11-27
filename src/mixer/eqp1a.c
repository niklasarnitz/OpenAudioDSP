/* SPDX-License-Identifier: GPL-3.0-only */
#include "openaudiodsp/eqp1a.h"

#include <float.h>
#include <math.h>
#include <string.h>

/* Processing order; one active bit each. */
enum { LF_BOOST = 1u, LF_ATTEN = 2u, HF_BOOST = 4u, HF_ATTEN = 8u, AMPLIFIER = 16u, FILTERS = 15u };

static unsigned activeSections(const float c[EQP1A_COEFFS]) {
    return (c[EQP1A_LF_MIX_LOW] != 0.0f || c[EQP1A_LF_MIX_BAND] != 0.0f ? LF_BOOST : 0u) |
           (c[EQP1A_LA_HIGH] != 0.0f || c[EQP1A_LA_DIRECT] != 1.0f ? LF_ATTEN : 0u) |
           (c[EQP1A_HF_MIX] != 0.0f ? HF_BOOST : 0u) | (c[EQP1A_HA_MIX] != 0.0f ? HF_ATTEN : 0u) |
           (c[EQP1A_DRIVE] > 0.0f ? AMPLIFIER : 0u);
}

static bool valid(const float c[EQP1A_COEFFS]) {
    for (unsigned i = 0; i < EQP1A_COEFFS; ++i) {
        /* The SHARC C library does not provide the C99 isfinite macro. */
        if (!(c[i] >= -FLT_MAX && c[i] <= FLT_MAX)) return false;
    }
    /* SVF state matrix: trace 2 a1 - 2 g a2, determinant 2 a1 + 2 g a2 - 1 with
     * a1 = 1 / (1 + g (g + k)); Jury: a1 > 0, g a2 > 0, a1 + g a2 < 1. */
    float a1 = 0.5f * c[EQP1A_LF_A1], ga2 = 0.5f * c[EQP1A_LF_G2] * c[EQP1A_LF_A2];
    return a1 > 0.0f && ga2 > 0.0f && a1 + ga2 < 1.0f &&
           c[EQP1A_LA_G2] > 0.0f && c[EQP1A_LA_G2] < 2.0f &&
           c[EQP1A_HF_A2] < 1.0f && fabsf(c[EQP1A_HF_A1]) < 1.0f + c[EQP1A_HF_A2] &&
           c[EQP1A_HA_G2] > 0.0f && c[EQP1A_HA_G2] < 2.0f && c[EQP1A_DRIVE] >= 0.0f;
}

bool eqp1aConfigure(Eqp1a *eq, const float coeffs[EQP1A_COEFFS], bool glide) {
    if (!valid(coeffs)) return false;

    if (glide) {
        /* Glide on a straight line from where the current glide is. Between two
         * stable one-poles or direct-form biquads every point is stable; the
         * LF SVF stays stable because its g is below 0.008 for every position,
         * so g a2 ~ g^2 stays far below 1 - a1 ~ g k (checked in the host test). */
        float r = (float)eq->ramp, from[EQP1A_COEFFS];
        for (unsigned i = 0; i < EQP1A_COEFFS; ++i) {
            from[i] = eq->target[i] - r * eq->step[i];
            eq->step[i] = (coeffs[i] - from[i]) * (1.0f / EQP1A_GLIDE_BLOCKS);
        }
        if (!(from[EQP1A_DRIVE] > 0.0f && coeffs[EQP1A_DRIVE] > 0.0f)) {
            eq->step[EQP1A_DRIVE] = 0.0f; /* switching the amplifier is immediate */
        }
        eq->active = (activeSections(from) & ~AMPLIFIER) | activeSections(coeffs);
        eq->ramp = EQP1A_GLIDE_BLOCKS;
    } else {
        memset(eq, 0, sizeof(*eq));
        eq->active = activeSections(coeffs);
    }
    memcpy(eq->target, coeffs, sizeof(eq->target));
    eq->post = coeffs[EQP1A_DRIVE] > 0.0f ? 1.0f / coeffs[EQP1A_DRIVE] : 0.0f;
    return true;
}

#pragma optimize_for_speed

void eqp1aProcess(Eqp1a *eq, float x[], size_t count) {
    const float *c = eq->target;
    float glide[EQP1A_COEFFS];
    float post = eq->post;
    unsigned active = eq->active;

    if (eq->ramp) {
        if (--eq->ramp) {
            /* 14 multiply-subtracts per block while gliding, none otherwise */
            float r = (float)eq->ramp;
            for (unsigned i = 0; i < EQP1A_COEFFS; ++i) glide[i] = eq->target[i] - r * eq->step[i];
            c = glide;
            if (eq->step[EQP1A_DRIVE] != 0.0f) post = 1.0f / glide[EQP1A_DRIVE];
        } else {
            /* At the target: identity sections stop and later restart from silence. */
            unsigned stop = active & ~activeSections(eq->target);
            if (stop & LF_BOOST) eq->lfZ1 = eq->lfZ2 = 0.0f;
            if (stop & LF_ATTEN) eq->laZ = 0.0f;
            if (stop & HF_BOOST) eq->hfZ1 = eq->hfZ2 = 0.0f;
            if (stop & HF_ATTEN) eq->haZ = 0.0f;
            eq->active = active &= ~stop;
        }
    }

    if ((active & FILTERS) == FILTERS) {
        /* Every filter in: one loop saves three loads and stores per sample. */
        float a1 = c[EQP1A_LF_A1], a2 = c[EQP1A_LF_A2], g2 = c[EQP1A_LF_G2];
        float mixLow = c[EQP1A_LF_MIX_LOW], mixBand = c[EQP1A_LF_MIX_BAND];
        float laG2 = c[EQP1A_LA_G2], laDirect = c[EQP1A_LA_DIRECT], laHigh = c[EQP1A_LA_HIGH];
        float hfA1 = c[EQP1A_HF_A1], hfA2 = c[EQP1A_HF_A2], hfMix = c[EQP1A_HF_MIX];
        float haG2 = c[EQP1A_HA_G2], haMix = c[EQP1A_HA_MIX];
        float z1 = eq->lfZ1, z2 = eq->lfZ2, laZ = eq->laZ, hfZ1 = eq->hfZ1, hfZ2 = eq->hfZ2, haZ = eq->haZ;
        for (size_t n = 0; n < count; ++n) {
            float in = x[n];
            float band = a1 * z1 + a2 * (in - z2);
            float y = (in + mixLow * z2) + mixBand * band;
            z1 = band - z1;
            z2 += g2 * band;
            float t = y - laZ;
            laZ += laG2 * t;
            y = laDirect * y + laHigh * t;
            float bx = hfMix * y;
            float peak = bx - hfZ1;
            hfZ1 = hfA1 * peak + hfZ2;
            hfZ2 = bx + hfA2 * peak;
            y += peak;
            t = y - haZ;
            haZ += haG2 * t;
            x[n] = y + haMix * t;
        }
        eq->lfZ1 = z1; eq->lfZ2 = z2; eq->laZ = laZ;
        eq->hfZ1 = hfZ1; eq->hfZ2 = hfZ2; eq->haZ = haZ;
        active &= ~FILTERS;
    }

    /* Otherwise one loop per section, so that inactive ones cost nothing and
     * each keeps its coefficients and state in registers. */
    if (active & LF_BOOST) {
        /* band = a1 z1 + a2 (x - z2); z1 <- 2 band - z1; z2 <- z2 + 2 g band.
         * z1 is kept halved, so its update is one subtraction; the output
         * x + mixLow (z2 + g band) + mixBand band has g mixLow folded into mixBand. */
        float a1 = c[EQP1A_LF_A1], a2 = c[EQP1A_LF_A2], g2 = c[EQP1A_LF_G2];
        float mixLow = c[EQP1A_LF_MIX_LOW], mixBand = c[EQP1A_LF_MIX_BAND];
        float z1 = eq->lfZ1, z2 = eq->lfZ2;
        for (size_t n = 0; n < count; ++n) {
            float in = x[n];
            float band = a1 * z1 + a2 * (in - z2);
            x[n] = (in + mixLow * z2) + mixBand * band;
            z1 = band - z1;
            z2 += g2 * band;
        }
        eq->lfZ1 = z1;
        eq->lfZ2 = z2;
    }
    if (active & LF_ATTEN) {
        /* x + mix low = (1 + mix) x - mix (1 - g) t: three additions instead of four */
        float g2 = c[EQP1A_LA_G2], direct = c[EQP1A_LA_DIRECT], high = c[EQP1A_LA_HIGH];
        float z = eq->laZ;
        for (size_t n = 0; n < count; ++n) {
            float in = x[n];
            float t = in - z;
            z += g2 * t;
            x[n] = direct * in + high * t;
        }
        eq->laZ = z;
    }
    if (active & HF_BOOST) {
        /* Transposed direct form with both states negated, so that every
         * update is one multiply-add. */
        float a1 = c[EQP1A_HF_A1], a2 = c[EQP1A_HF_A2], mix = c[EQP1A_HF_MIX];
        float z1 = eq->hfZ1, z2 = eq->hfZ2;
        for (size_t n = 0; n < count; ++n) {
            float in = x[n];
            float bx = mix * in;
            float band = bx - z1;
            z1 = a1 * band + z2;
            z2 = bx + a2 * band;
            x[n] = in + band;
        }
        eq->hfZ1 = z1;
        eq->hfZ2 = z2;
    }
    if (active & HF_ATTEN) {
        float g2 = c[EQP1A_HA_G2], mix = c[EQP1A_HA_MIX], z = eq->haZ;
        for (size_t n = 0; n < count; ++n) {
            float in = x[n];
            float t = in - z;
            z += g2 * t;
            x[n] = in + mix * t;
        }
        eq->haZ = z;
    }
    if (active & AMPLIFIER) {
        /* push-pull amplifier: odd orders only, hard limit at |u| = 1 */
        float drive = c[EQP1A_DRIVE], cubic = post * (-1.0f / 3.0f);
        for (size_t n = 0; n < count; ++n) {
            float u = fminf(fmaxf(drive * x[n], -1.0f), 1.0f);
            x[n] = u * (post + cubic * (u * u));
        }
    }
}
