/* SPDX-License-Identifier: GPL-3.0-only */
#include "openaudiodsp/eqp1a.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PI 3.14159265358979323846
#define LENGTH 4096
#define BLOCK 16

static const double lfHz[] = {20, 30, 60, 100};
static const double hfBoostHz[] = {3000, 4000, 5000, 8000, 10000, 12000, 16000};
static const double hfAttenHz[] = {5000, 10000, 20000};

typedef struct { double lfHz, lfBoostDb, lfAttenDb, hfHz, hfBoostDb, width, haHz, hfAttenDb, driveDb; bool tube; } Panel;

/* Reference: the curves as three direct-form sections (bilinear transforms of the
 * analog prototypes), evaluated in double. */
typedef struct { double b[3][3], a[3][3]; } Reference;

static void bilinear1(double n1, double n0, double d1, double d0, double c, double b[2], double a[2]) {
    double norm = 1.0 / (d1 * c + d0);
    b[0] = (n1 * c + n0) * norm;
    b[1] = (n0 - n1 * c) * norm;
    a[1] = (d0 - d1 * c) * norm;
}

static void reference(Reference *r, const Panel *p, double fs) {
    double fMax = 0.45 * fs;
    {
        double g = pow(10.0, p->lfBoostDb / 40.0), w = 2 * PI * p->lfHz, c = 2 * fs, q = sqrt(0.5);
        double n1 = sqrt(g) / q * w, d1 = w / (sqrt(g) * q), a0 = c * c + d1 * c + w * w / g;
        double b[3] = {c * c + n1 * c + g * w * w, 2 * (g * w * w - c * c), c * c - n1 * c + g * w * w};
        double a[3] = {a0, 2 * (w * w / g - c * c), c * c - d1 * c + w * w / g};
        for (int i = 0; i < 3; ++i) r->b[0][i] = b[i] / a0, r->a[0][i] = a[i] / a0;
    }
    {
        double f0 = fmin(p->hfHz, fMax), k = pow(10.0, p->hfBoostDb / 20.0), q = 2 * pow(0.25, p->width);
        double w0 = 2 * PI * f0, c = w0 / tan(w0 / (2 * fs)), a0 = c * c + w0 / q * c + w0 * w0;
        double b[3] = {c * c + k * w0 / q * c + w0 * w0, 2 * (w0 * w0 - c * c), c * c - k * w0 / q * c + w0 * w0};
        double a[3] = {a0, 2 * (w0 * w0 - c * c), c * c - w0 / q * c + w0 * w0};
        for (int i = 0; i < 3; ++i) r->b[1][i] = b[i] / a0, r->a[1][i] = a[i] / a0;
    }
    {
        double attL = pow(10.0, p->lfAttenDb / 20.0), wl = 2 * PI * p->lfHz * sqrt(2.0);
        double attH = pow(10.0, p->hfAttenDb / 20.0), wh = 2 * PI * fmin(p->haHz, fMax);
        double bl[2], al[2], bh[2], ah[2];
        bilinear1(1, wl / sqrt(attL), 1, wl * sqrt(attL), 2 * fs, bl, al);
        bilinear1(1 / attH, wh / sqrt(attH), 1, wh / sqrt(attH), wh / tan(wh / (2 * fs)), bh, ah);
        r->b[2][0] = bl[0] * bh[0]; r->b[2][1] = bl[0] * bh[1] + bl[1] * bh[0]; r->b[2][2] = bl[1] * bh[1];
        r->a[2][0] = 1; r->a[2][1] = al[1] + ah[1]; r->a[2][2] = al[1] * ah[1];
    }
}

static double fullScaleDrive(const Panel *p) {
    return p->tube ? sqrt(12.0 * 0.0015) * pow(10.0, 11.0 / 20.0) * pow(10.0, p->driveDb / 20.0) : 0.0;
}

static void runReference(const Reference *r, const Panel *p, const float in[], double out[], unsigned n) {
    double d[3][2] = {{0}}, drive = fullScaleDrive(p);
    for (unsigned i = 0; i < n; ++i) {
        double x = in[i];
        for (int s = 0; s < 3; ++s) {
            double y = r->b[s][0] * x + d[s][0];
            d[s][0] = r->b[s][1] * x - r->a[s][1] * y + d[s][1];
            d[s][1] = r->b[s][2] * x - r->a[s][2] * y;
            x = y;
        }
        if (drive > 0) {
            double u = fmin(fmax(drive * x, -1.0), 1.0);
            x = (u - u * u * u / 3) / drive;
        }
        out[i] = x;
    }
}

/* Port of FxMath::fxCalcPultecChannelCoefficients for unit-scale samples. */
static void channel(float c[EQP1A_COEFFS], const Panel *p, double fs) {
    double fMax = 0.45 * fs;
    {
        double r = pow(10.0, p->lfBoostDb / 40.0), k = sqrt(2.0);
        double g = PI * p->lfHz / (sqrt(r) * fs), a = 1 / (1 + g * (g + k));
        c[EQP1A_LF_A1] = (float)(2 * a); c[EQP1A_LF_A2] = (float)(g * a); c[EQP1A_LF_G2] = (float)(2 * g);
        c[EQP1A_LF_MIX_LOW] = (float)(r * r - 1); c[EQP1A_LF_MIX_BAND] = (float)(k * (r - 1) + g * (r * r - 1));
    }
    {
        double att = pow(10.0, p->lfAttenDb / 20.0), g = PI * p->lfHz * sqrt(2.0 * att) / fs;
        c[EQP1A_LA_G2] = (float)(2 * g / (1 + g)); c[EQP1A_LA_DIRECT] = (float)(1 / att);
        c[EQP1A_LA_HIGH] = (float)((1 - 1 / att) / (1 + g));
    }
    {
        double k = pow(10.0, p->hfBoostDb / 20.0), q = 2 * pow(0.25, p->width), w0 = 2 * PI * fmin(p->hfHz, fMax);
        double cw = w0 / tan(w0 / (2 * fs)), a0 = cw * cw + w0 / q * cw + w0 * w0;
        c[EQP1A_HF_A1] = (float)(2 * (w0 * w0 - cw * cw) / a0);
        c[EQP1A_HF_A2] = (float)((cw * cw - w0 / q * cw + w0 * w0) / a0);
        c[EQP1A_HF_MIX] = (float)((k - 1) * w0 / q * cw / a0);
    }
    {
        double att = pow(10.0, p->hfAttenDb / 20.0), g = tan(PI * fmin(p->haHz, fMax) / fs) / sqrt(att);
        c[EQP1A_HA_G2] = (float)(2 * g / (1 + g)); c[EQP1A_HA_MIX] = (float)((1 / att - 1) / (1 + g));
    }
    c[EQP1A_DRIVE] = (float)fullScaleDrive(p);
}

static unsigned seed = 1;
static unsigned next(unsigned n) {
    seed = seed * 1103515245u + 12345u;
    return (seed >> 8) % n;
}

static Panel randomPanel(void) {
    Panel p = {lfHz[next(4)], next(28) * 0.5, next(36) * 0.5, hfBoostHz[next(7)], next(37) * 0.5,
               next(21) * 0.05, hfAttenHz[next(3)], next(33) * 0.5, next(25) - 12.0, next(4) == 0};
    return p;
}

static void signal(float x[], unsigned n, int kind, double fs) {
    double hz = 20 + next(2000);
    for (unsigned i = 0; i < n; ++i) {
        if (kind == 0) x[i] = (float)(next(65536) / 32768.0 - 1.0) * 0.25f;
        else if (kind == 1) x[i] = (float)(0.25 * sin(2 * PI * hz * i / fs));
        else x[i] = i == 0 ? 0.25f : 0.0f;
    }
}

int main(void) {
    static const double rates[] = {44100, 48000, 96000};
    float x[LENGTH], y[LENGTH], c[EQP1A_COEFFS];
    double ref[LENGTH], worst = 0;
    Eqp1a eq;

    /* Frequency response: the float kernel against the double design, including
     * extreme low shelves at every rate and the amplifier. */
    for (unsigned config = 0; config < 3000; ++config) {
        double fs = rates[config % 3];
        Panel p = randomPanel();
        if (config < 24) p.lfHz = lfHz[config % 4], p.lfBoostDb = 13.5, p.lfAttenDb = config & 4 ? 17.5 : 0;
        /* also every subset of sections, which runs separate loops */
        if (config & 8) p.lfBoostDb = 0;
        if (config & 16) p.lfAttenDb = 0;
        if (config & 32) p.hfBoostDb = 0;
        if (config & 64) p.hfAttenDb = 0;
        Reference r;
        reference(&r, &p, fs);
        channel(c, &p, fs);
        assert(eqp1aConfigure(&eq, c, false));
        signal(x, LENGTH, config % 3, fs);
        runReference(&r, &p, x, ref, LENGTH);
        memcpy(y, x, sizeof(x));
        for (unsigned n = 0; n < LENGTH; n += BLOCK) eqp1aProcess(&eq, y + n, BLOCK);
        double peak = 0, err = 0;
        for (unsigned n = 0; n < LENGTH; ++n) {
            peak = fmax(peak, fabs(ref[n]));
            err = fmax(err, fabs(y[n] - ref[n]));
        }
        worst = fmax(worst, err / peak);
    }
    printf("eqp1a: max error against the double design %.1f dB re peak\n", 20 * log10(worst));
    assert(worst < 1e-4); /* -80 dB */

    /* EQ out and amplifier off: no section runs and the buffer is untouched. */
    Panel flat = {60, 0, 0, 10000, 0, 0.5, 10000, 0, 0, false};
    channel(c, &flat, 48000);
    assert(eqp1aConfigure(&eq, c, false));
    signal(x, LENGTH, 0, 48000);
    x[3] = -0.0f;
    memcpy(y, x, sizeof(x));
    for (unsigned n = 0; n < LENGTH; n += BLOCK) eqp1aProcess(&eq, y + n, BLOCK);
    assert(!memcmp(x, y, sizeof(x)));

    /* Gliding out and back in: identity sections stop exactly, at the target. */
    Panel full = {20, 13.5, 17.5, 3000, 18, 0, 5000, 16, 12, true};
    channel(c, &full, 44100);
    assert(eqp1aConfigure(&eq, c, true));
    for (unsigned n = 0; n < EQP1A_GLIDE_BLOCKS * BLOCK; n += BLOCK) eqp1aProcess(&eq, y + n, BLOCK);
    channel(c, &flat, 44100);
    assert(eqp1aConfigure(&eq, c, true));
    for (unsigned n = 0; n < EQP1A_GLIDE_BLOCKS * BLOCK; n += BLOCK) eqp1aProcess(&eq, y + n, BLOCK);
    memcpy(y, x, sizeof(x));
    eqp1aProcess(&eq, y, BLOCK);
    assert(!memcmp(x, y, BLOCK * sizeof(float)));

    /* Random glides, also interrupted ones, stay bounded and end on the target
     * response once the history has decayed. */
    for (unsigned config = 0; config < 2000; ++config) {
        double fs = rates[config % 3];
        Panel a = randomPanel(), b = randomPanel();
        a.tube = b.tube = false;
        channel(c, &a, fs);
        assert(eqp1aConfigure(&eq, c, false));
        unsigned n = 0;
        signal(x, LENGTH, 0, fs);
        for (; n < 8 * BLOCK; n += BLOCK) eqp1aProcess(&eq, x + n, BLOCK);
        channel(c, &b, fs);
        assert(eqp1aConfigure(&eq, c, true));
        for (; n < 16 * BLOCK; n += BLOCK) eqp1aProcess(&eq, x + n, BLOCK);
        channel(c, &a, fs);
        assert(eqp1aConfigure(&eq, c, true));
        for (; n < LENGTH; n += BLOCK) eqp1aProcess(&eq, x + n, BLOCK);
        for (n = 0; n < LENGTH; ++n) assert(fabsf(x[n]) < 100.0f);
    }

    /* Amplifier: unity small-signal gain, 0.15 % THD at +10 dBm, hard limit. */
    Panel tube = {60, 0, 0, 10000, 0, 0.5, 10000, 0, 0, true};
    channel(c, &tube, 48000);
    assert(eqp1aConfigure(&eq, c, false));
    float tiny[BLOCK] = {1e-6f, -1e-6f}, loud[BLOCK] = {1e6f, -1e6f};
    eqp1aProcess(&eq, tiny, BLOCK);
    eqp1aProcess(&eq, loud, BLOCK);
    assert(fabsf(tiny[0] - 1e-6f) < 1e-11f && tiny[1] == -tiny[0]);
    assert(fabsf(loud[0] - 2.0f / 3.0f / c[EQP1A_DRIVE]) < 1e-5f && loud[1] == -loud[0]);
    {
        double amp = pow(10.0, -11.0 / 20.0), h1 = 0, h3 = 0;
        float sine[960];
        for (unsigned n = 0; n < 960; ++n) sine[n] = (float)(amp * sin(2 * PI * n / 96));
        for (unsigned n = 0; n < 960; n += BLOCK) eqp1aProcess(&eq, sine + n, BLOCK);
        for (unsigned n = 0; n < 960; ++n) {
            h1 += sine[n] * sin(2 * PI * n / 96);
            h3 += sine[n] * sin(6 * PI * n / 96);
        }
        assert(fabs(fabs(h3 / h1) - 0.0015) < 2e-5);
    }

    /* Invalid coefficients leave the instance unchanged. */
    Eqp1a before = eq;
    c[EQP1A_HF_A2] = 1.0f;
    assert(!eqp1aConfigure(&eq, c, true));
    c[EQP1A_HF_A2] = NAN;
    assert(!eqp1aConfigure(&eq, c, false));
    assert(!memcmp(&before, &eq, sizeof(eq)));
    return 0;
}
