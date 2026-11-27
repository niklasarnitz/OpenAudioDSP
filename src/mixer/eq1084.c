/* SPDX-License-Identifier: GPL-3.0-only */
#include "openaudiodsp/eq1084.h"

#include <float.h>
#include <math.h>

#define PI 3.14159265358979323846

/* Fixed processing order; each filter owns its biquads[] slot and stage bit. */
enum { HIGH_PASS, LOW_PASS, LOW_SHELF, MID_PEAK, HIGH_SHELF };
#define INPUT_MUTED (1u << 5)

/* BA211/A: electrical values by faceplate position. See README for sources. */
static const struct {
    unsigned hz;
    double henries, nanofarads, coilOhms;
} midPositions[] = {
    {360, 2.0, 100.0, 85}, {700, 1.1, 47.0, 59}, {1600, 0.45, 22.0, 35},
    {3200, 0.2, 12.2, 32}, {4800, 0.2, 4.7, 32}, {7200, 0.2, 2.42, 32}
};

static bool validPosition(unsigned hz, const unsigned positions[], size_t count) {
    if (!hz) return true;
    for (size_t i = 0; i < count; ++i) {
        if (hz == positions[i]) return true;
    }
    return false;
}

static double gainDb(float db, float limit) {
    return db > limit ? limit : db < -limit ? -limit : db;
}

static bool finiteGain(float db) {
    /* The SHARC C library does not provide the C99 isfinite macro. */
    return db >= -FLT_MAX && db <= FLT_MAX;
}

/* Two trapezoidal integrators with feedback. Store integrator gains directly
 * rather than subtracting nearly equal polynomial coefficients near DC. */
static void addBiquad(Eq1084 *eq, unsigned i, double g, double damping,
                      double mixInput, double mixBand, double mixLow) {
    eq->stages |= 1u << i;
    double a1 = 1.0 / (1.0 + g * (g + damping));
    eq->biquads[i].g = (float)g;
    eq->biquads[i].a1 = (float)a1;
    eq->biquads[i].a2 = (float)(g * a1);
    eq->biquads[i].mixInput = (float)mixInput;
    eq->biquads[i].mixBand = (float)mixBand;
    eq->biquads[i].mixLow = (float)mixLow;
}

static void addCut(Eq1084 *eq, bool highPass, unsigned hz, double rate) {
    if (!hz) return;

    /* Bilinear transform of the third-order Butterworth poles: one real
     * pole and a second-order pair with Q=1, prewarped at the cutoff. */
    double k = tan(PI * hz / rate);
    eq->poles[highPass ? HIGH_PASS : LOW_PASS].g = (float)(k / (1.0 + k));

    if (highPass) addBiquad(eq, HIGH_PASS, k, 1.0, 1.0, -1.0, -1.0);
    else addBiquad(eq, LOW_PASS, k, 1.0, 0.0, 0.0, 1.0);
}

static void addShelf(Eq1084 *eq, bool high, unsigned hz, double db, double rate) {
    if (!hz || db == 0.0) return;

    /* The Audio EQ Cookbook's monotonic shelf (S=1), expressed as a mix of
     * the input and two integrator outputs with a gain-dependent pole scale. */
    double g = tan(PI * hz / rate);
    double a = pow(10.0, db / 40.0);
    double root = sqrt(a);
    double damping = sqrt(2.0);
    if (high) addBiquad(eq, HIGH_SHELF, g * root, damping, a * a, damping * (a - a * a), 1.0 - a * a);
    else addBiquad(eq, LOW_SHELF, g / root, damping, 1.0, damping * (a - 1.0), a * a - 1.0);
}

static void addMid(Eq1084 *eq, size_t pos, bool highQ, double db, double rate) {
    if (db == 0.0) return;
    double l = midPositions[pos].henries;
    double c = midPositions[pos].nanofarads * 1e-9;
    double r0 = midPositions[pos].coilOhms + (highQ ? 6800.0 * 7500.0 / 14300.0 : 6800.0);
    // At 1.6 kHz the first winding tap has a 220 kΩ shunt. Approximate
    // its loss at resonance as a series resistance, neglecting tap coupling.
    if (midPositions[pos].hz == 1600) r0 += l / (c * 220000.0);

    // With an ideal summing amplifier, the RLC sees the pot's Thévenin
    // resistance plus r0 and a feedback arm. Solve for the boost-side wiper
    // that gives the requested peak; reflect it for cut. Where the idealized
    // pot runs out of travel, keep its endpoint damping and honor panel gain.
    double peak = pow(10.0, fabs(db) / 20.0);
    double feedback = 6800.0 + 2.0 * 8200.0;
    double a = 10000.0 * (peak - 1.0);
    double b = a + feedback * (peak + 1.0);
    double d = feedback - r0 * (peak - 1.0);
    double p = d > 0.0 ? 2.0 * d / (b + sqrt(b * b - 4.0 * a * d)) : 0.0;
    if (db < 0.0) p = 1.0 - p;
    double damping = (r0 + 10000.0 * p * (1.0 - p) + feedback * p) / sqrt(l / c);
    /* Anchor the center to the published detent; use the reduced circuit
     * for damping, not to infer a switch position's exact measured center. */
    double g = tan(PI * midPositions[pos].hz / rate);
    addBiquad(eq, MID_PEAK, g, damping, 1.0, damping * ((db > 0.0 ? peak : 1.0 / peak) - 1.0), 0.0);
}

bool eq1084ConfigureScaled(Eq1084 *eq, const Eq1084Settings *s, float sampleRate, float fullScale) {
    static const unsigned hp[] = {45, 70, 160, 360};
    static const unsigned lp[] = {6000, 8000, 10000, 14000, 18000};
    static const unsigned low[] = {35, 60, 110, 220};
    static const unsigned high[] = {10000, 12000, 16000};
    size_t mid = 0;
    size_t midCount = sizeof(midPositions) / sizeof(midPositions[0]);
    while (mid < midCount && midPositions[mid].hz != s->midHz) ++mid;
    if (!(sampleRate >= 44100.0f && sampleRate <= 96000.0f) || !(fullScale >= 1.0f && fullScale <= FLT_MAX) ||
        !finiteGain(s->lowDb) || !finiteGain(s->midDb) || !finiteGain(s->highDb) ||
        !validPosition(s->highPassHz, hp, sizeof(hp) / sizeof(hp[0])) ||
        !validPosition(s->lowPassHz, lp, sizeof(lp) / sizeof(lp[0])) ||
        !validPosition(s->lowHz, low, sizeof(low) / sizeof(low[0])) ||
        (s->midHz && mid == midCount) ||
        !validPosition(s->highHz, high, sizeof(high) / sizeof(high[0]))) {
        return false;
    }

    float gain = 1.0f;
    switch (s->input) {
        case EQ1084_DIRECT: break;
        case EQ1084_INPUT_OFF: gain = 0.0f; break;
        case EQ1084_LINE:
        case EQ1084_MIC: {
            int min = s->input == EQ1084_LINE ? -10 : 20;
            int max = s->input == EQ1084_LINE ? 20 : 80;
            if (s->inputGainDb < min || s->inputGainDb > max || s->inputGainDb % 5) return false;
            gain = (float)pow(10.0, s->inputGainDb / 20.0);
            break;
        }
        default: return false;
    }

    *eq = (Eq1084){0};
    float polarity = s->invertPolarity ? -1.0f : 1.0f;
    if (s->analogEnabled && gain != 0.0f) {
        // Normalize a +20 dBu sine peak to 1 for the distortion model.
        eq->gain = (gain * 1.584893192f) / fullScale; // +4 dB: +24 dBu at digital full scale
        eq->analogOutScale = (polarity * 0.630957344f) * fullScale;
    } else {
        eq->gain = polarity * gain;
    }
    if (gain == 0.0f) eq->stages = INPUT_MUTED;
    if (!s->eqEnabled || gain == 0.0f) return true;

    addCut(eq, true, s->highPassHz, sampleRate);
    addCut(eq, false, s->lowPassHz, sampleRate);
    addShelf(eq, false, s->lowHz, gainDb(s->lowDb, 16.0f), sampleRate);
    if (s->midHz) addMid(eq, mid, s->highQ, gainDb(s->midDb, s->highQ ? 18.0f : 12.0f), sampleRate);
    addShelf(eq, true, s->highHz, gainDb(s->highDb, 16.0f), sampleRate);
    return true;
}

bool eq1084Configure(Eq1084 *eq, const Eq1084Settings *s, float sampleRate) {
    return eq1084ConfigureScaled(eq, s, sampleRate, 1.0f);
}

bool eq1084ReconfigureScaled(Eq1084 *eq, const Eq1084Settings *s, float sampleRate, float fullScale) {
    Eq1084 next;
    if (!eq1084ConfigureScaled(&next, s, sampleRate, fullScale)) return false;
    const unsigned retained = eq->stages & next.stages;
    for (unsigned i = 0; i < 5; ++i) {
        if (!(retained & (1u << i))) continue;
        next.biquads[i].z1 = eq->biquads[i].z1;
        next.biquads[i].z2 = eq->biquads[i].z2;
        if (i < 2) next.poles[i].z = eq->poles[i].z;
    }
#ifdef EQ1084_EXPERIMENTAL_ANTIALIAS
    if (next.analogOutScale != 0.0f && eq->analogOutScale != 0.0f && next.gain == eq->gain)
        next.antialias = eq->antialias;
#endif
    *eq = next;
    return true;
}

void eq1084Reset(Eq1084 *eq) {
    for (unsigned i = 0; i < 2; ++i) eq->poles[i].z = 0.0f;
    for (unsigned i = 0; i < 5; ++i) eq->biquads[i].z1 = eq->biquads[i].z2 = 0.0f;
#ifdef EQ1084_EXPERIMENTAL_ANTIALIAS
    for (unsigned i = 0; i < 8; ++i) eq->antialias.input[i] = eq->antialias.residual[i] = 0.0f;
    eq->antialias.next = 0;
#endif
}

#pragma optimize_for_speed

static inline float saturate1084(float x) {
    const float cubic = 0.002f;       // ~0.05% THD at +20 dBu, unity small-signal slope
    const float knee = 1.412537545f;  // +23 dBu, assumed
    const float limit = 2.238721139f; // +27 dBu, assumed (> +26 dBu spec)
    const float kneeOut = knee * (1.0f - cubic * knee * knee);
    const float rise = 2.0f * (limit - kneeOut);
    const float span = rise / (1.0f - 3.0f * cubic * knee * knee);
    float mag = fabsf(x);
    if (mag <= knee) return x * (1.0f - cubic * x * x);
    float y = limit;
    if (mag < knee + span) {
        // Match the cubic's slope at the knee and taper to zero slope.
        float t = (mag - knee) * (1.0f / span);
        y = kneeOut + rise * t * (1.0f - t * t * (1.0f - 0.5f * t));
    }
    return x < 0.0f ? -y : y;
}

#ifdef EQ1084_EXPERIMENTAL_ANTIALIAS
/* A symmetric 15-tap halfband, fit for 0..0.38*pi with unity DC gain.
 * Only this phase needs multiplications: the other phase is a pure delay. */
static inline float halfbandPhase(const float ring[8], unsigned n) {
    return -0.01433403f * (ring[n] + ring[(n - 7) & 7u])
           + 0.03876700f * (ring[(n - 1) & 7u] + ring[(n - 6) & 7u])
           - 0.08760971f * (ring[(n - 2) & 7u] + ring[(n - 5) & 7u])
           + 0.31317674f * (ring[(n - 3) & 7u] + ring[(n - 4) & 7u]);
}

static inline float saturationResidual(float x) {
    // Avoid subtracting two nearly equal floats in the small-signal region.
    return fabsf(x) <= 1.412537545f ? -0.002f * x * x * x : saturate1084(x) - x;
}

static void processAnalog2x(Eq1084 *eq, float samples[], size_t count) {
    unsigned n = eq->antialias.next;
    for (size_t i = 0; i < count; ++i) {
        eq->antialias.input[n] = eq->gain * samples[i];
        eq->antialias.residual[n] = saturationResidual(2.0f * halfbandPhase(eq->antialias.input, n));
        const float dry = eq->antialias.input[(n + 1) & 7u];
        // Reconstruct only the nonlinear residual; keep the delayed dry path flat.
        samples[i] = eq->analogOutScale * (dry + 0.5f * saturationResidual(dry)
                                          + halfbandPhase(eq->antialias.residual, n));
        n = (n + 1) & 7u;
    }
    eq->antialias.next = n;
}
#endif

/* Trapezoidal SVF core shared by every biquad. Advancing z2 by the integrator
 * input it already has (z2 + 2gb) and z1 as 2b - z1 saves additions, which
 * bound the SHARC's multiply/add pairs. */
#define SVF_CORE(x)                     \
    float t = (x) - z2;                 \
    float band = a1 * z1 + a2 * t;      \
    float gBand = g * band;             \
    float low = z2 + gBand;             \
    z1 = 2.0f * band - z1;              \
    z2 = low + gBand

void eq1084Process(Eq1084 *eq, float samples[], size_t count) {
    if (eq->gain == 0.0f) {
        if (eq->stages == INPUT_MUTED)
            for (size_t n = 0; n < count; ++n) samples[n] = 0.0f;
        return;
    }

    const unsigned stages = eq->stages;
    // A single trapezoidal integrator each. Its high pass x - (z + g(x - z))
    // is (1 - g)(x - z); one loop runs both poles when both cuts are in.
    if (stages & (1u << HIGH_PASS)) {
        float g = eq->poles[HIGH_PASS].g, z = eq->poles[HIGH_PASS].z;
        float g2 = g + g, high = 1.0f - g;
        if (stages & (1u << LOW_PASS)) {
            float lg = eq->poles[LOW_PASS].g, lz = eq->poles[LOW_PASS].z;
            for (size_t n = 0; n < count; ++n) {
                float t = samples[n] - z;
                z += g2 * t;
                float v = lg * (high * t - lz);
                float low = lz + v;
                lz = low + v;
                samples[n] = low;
            }
            eq->poles[LOW_PASS].z = lz;
        } else {
            for (size_t n = 0; n < count; ++n) {
                float t = samples[n] - z;
                z += g2 * t;
                samples[n] = high * t;
            }
        }
        eq->poles[HIGH_PASS].z = z;
    } else if (stages & (1u << LOW_PASS)) {
        float g = eq->poles[LOW_PASS].g, z = eq->poles[LOW_PASS].z;
        for (size_t n = 0; n < count; ++n) {
            float v = g * (samples[n] - z);
            float low = z + v;
            z = low + v;
            samples[n] = low;
        }
        eq->poles[LOW_PASS].z = z;
    }

    // Each filter has its own loop so that fixed output mixes cost nothing.
    for (unsigned i = 0, active = stages; active; ++i, active >>= 1) {
        if (!(active & 1u)) continue;
        float g = eq->biquads[i].g, a1 = eq->biquads[i].a1, a2 = eq->biquads[i].a2;
        float mixInput = eq->biquads[i].mixInput, mixBand = eq->biquads[i].mixBand;
        float mixLow = eq->biquads[i].mixLow;
        float z1 = eq->biquads[i].z1, z2 = eq->biquads[i].z2;
        switch (i) {
            case HIGH_PASS: {
                // x - band - low, with x - low = t - g * band.
                float high = 1.0f + g;
                for (size_t n = 0; n < count; ++n) {
                    SVF_CORE(samples[n]);
                    samples[n] = t - high * band;
                }
                break;
            }
            case LOW_PASS:
                for (size_t n = 0; n < count; ++n) {
                    SVF_CORE(samples[n]);
                    samples[n] = low;
                }
                break;
            case LOW_SHELF:
                for (size_t n = 0; n < count; ++n) {
                    float x = samples[n];
                    SVF_CORE(x);
                    samples[n] = x + mixBand * band + mixLow * low;
                }
                break;
            case MID_PEAK: {
                // No low-pass output: advance z2 by both integrator halves at once.
                float g2 = g + g;
                for (size_t n = 0; n < count; ++n) {
                    float x = samples[n];
                    float band = a1 * z1 + a2 * (x - z2);
                    z1 = 2.0f * band - z1;
                    z2 += g2 * band;
                    samples[n] = x + mixBand * band;
                }
                break;
            }
            default:
                for (size_t n = 0; n < count; ++n) {
                    float x = samples[n];
                    SVF_CORE(x);
                    samples[n] = mixInput * x + mixBand * band + mixLow * low;
                }
                break;
        }
        eq->biquads[i].z1 = z1;
        eq->biquads[i].z2 = z2;
    }

    if (eq->analogOutScale != 0.0f) {
#ifdef EQ1084_EXPERIMENTAL_ANTIALIAS
        processAnalog2x(eq, samples, count);
#else
        float gain = eq->gain, out = eq->analogOutScale;
        for (size_t n = 0; n < count; ++n) samples[n] = out * saturate1084(gain * samples[n]);
#endif
    } else if (eq->gain != 1.0f) {
        for (size_t n = 0; n < count; ++n) samples[n] *= eq->gain;
    }
}
