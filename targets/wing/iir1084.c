/* SPDX-License-Identifier: GPL-3.0-only */
#include "iir1084.h"

#include <float.h>
#include <math.h>

#if DBL_MANT_DIG < 53
#error Build the prototype with binary64 double (CCES -double-size-64)
#endif

#define PI 3.14159265358979323846

/* ADSP-214xx HRM 7-67: 1 sign, 8 exponent, 31 fraction bits, then transfer
 * [31:0] and [39:32] in the low bits of successive 32-bit DMA words. */
WingF40 wingF40Pack(double value) {
    uint32_t sign = value < 0.0 ? 0x80u : 0u;
    /* PCM has no NaN or signed zero; canonicalize both to silence. */
    if (value == 0.0 || isnan(value)) return (WingF40){0, 0};
    if (isinf(value)) return (WingF40){0x80000000u, sign | 0x7fu};
    int exp;
    double m = frexp(fabs(value), &exp);
    if (exp < -125) return (WingF40){0, sign}; /* SHARC flushes denormals. */
    double frac = ldexp(m - 0.5, 32);
    uint32_t bits = (uint32_t)frac;
    double rem = frac - bits;
    if (rem > 0.5 || (rem == 0.5 && (bits & 1u))) ++bits;
    if (bits == 0x80000000u) { bits = 0; ++exp; }
    if (exp > 128) return (WingF40){0x80000000u, sign | 0x7fu};
    unsigned biased = exp + 126;
    return (WingF40){((biased & 1u) << 31) | bits, sign | (biased >> 1)};
}

double wingF40Unpack(WingF40 value) {
    unsigned exp = ((value.hi & 0x7fu) << 1) | (value.lo >> 31);
    uint32_t frac = value.lo & 0x7fffffffu;
    double x = exp == 0 || (exp == 255 && frac) ? 0.0 : exp == 255 ? INFINITY :
        ldexp(1.0 + ldexp((double)frac, -31), (int)exp - 127);
    return (value.hi & 0x80u) ? -x : x;
}

static void add(Wing1084Channel *ch, double b0, double b1, double b2,
                double a0, double a1, double a2) {
    WingF40 *v = ch->coeff[ch->sections++];
    v[B0] = wingF40Pack(b0 / a0);
    v[B1] = wingF40Pack(b1 / a0);
    v[B2] = wingF40Pack(b2 / a0);
    v[NEG_A1] = wingF40Pack(-a1 / a0);
    v[NEG_A2] = wingF40Pack(-a2 / a0);
}

/* First-order sections commute in the linear model; combine the two real
 * poles into one biquad when both cuts are active. */
static void addRealPoles(Wing1084Channel *ch, unsigned hp, unsigned lp) {
    double h[] = {1, 0}, l[] = {1, 0}, ah[] = {1, 0}, al[] = {1, 0};
    if (hp) {
        double g = tan(PI * hp / WING_SAMPLE_RATE);
        h[0] = 1; h[1] = -1; ah[0] = 1 + g; ah[1] = g - 1;
    }
    if (lp) {
        double g = tan(PI * lp / WING_SAMPLE_RATE);
        l[0] = g; l[1] = g; al[0] = 1 + g; al[1] = g - 1;
    }
    add(ch, h[0]*l[0], h[0]*l[1]+h[1]*l[0], h[1]*l[1],
        ah[0]*al[0], ah[0]*al[1]+ah[1]*al[0], ah[1]*al[1]);
}

/* Same trapezoidal SVF transfer as eq1084.c. With q=z^-1 and s=(1-q)/(1+q),
 * D=s²+d*g*s+g², B=g*s/D, L=g²/D. Expand in q and normalize in double;
 * never round a DF2 coefficient to float before packing to 40 bits. */
static void addSvf(Wing1084Channel *ch, double g, double d, double in, double band, double low) {
    double g2 = g*g, dg = d*g;
    double s2 = in, s1 = dg*in + g*band, s0 = g2*(in + low);
    add(ch, s2+s1+s0, 2*(s0-s2), s2-s1+s0, 1+dg+g2, 2*(g2-1), 1-dg+g2);
}

static double clampDb(double db, double limit) {
    return fmax(-limit, fmin(limit, db));
}

static void addShelf(Wing1084Channel *ch, bool high, unsigned hz, double db) {
    if (!hz || !db) return;
    double g = tan(PI * hz / WING_SAMPLE_RATE), a = pow(10.0, db / 40.0);
    double root = sqrt(a), d = sqrt(2.0);
    if (high) addSvf(ch, g * root, d, a*a, d*(a-a*a), 1-a*a);
    else addSvf(ch, g / root, d, 1, d*(a-1), a*a-1);
}

static void addMid(Wing1084Channel *ch, unsigned hz, bool highQ, double db) {
    /* BA211/A values and pot model from eq1084.c, before the SVF float casts. */
    static const struct { unsigned hz; double l, nf, ohms; } pos[] = {
        {360, 2.0, 100.0, 85}, {700, 1.1, 47.0, 59}, {1600, 0.45, 22.0, 35},
        {3200, 0.2, 12.2, 32}, {4800, 0.2, 4.7, 32}, {7200, 0.2, 2.42, 32}
    };
    if (!hz || !db) return;
    unsigned i = 0;
    while (i < sizeof(pos) / sizeof(pos[0]) && pos[i].hz != hz) ++i;
    if (i == sizeof(pos) / sizeof(pos[0])) return; /* Validated by eq1084Configure. */
    double l = pos[i].l, c = pos[i].nf * 1e-9;
    double r = pos[i].ohms + (highQ ? 6800.0 * 7500.0 / 14300.0 : 6800.0);
    if (hz == 1600) r += l / (c * 220000.0);
    double peak = pow(10.0, fabs(db) / 20.0), feedback = 6800.0 + 2.0 * 8200.0;
    double a = 10000.0 * (peak - 1.0), b = a + feedback * (peak + 1.0);
    double d = feedback - r * (peak - 1.0);
    double p = d > 0.0 ? 2.0 * d / (b + sqrt(b*b - 4.0*a*d)) : 0.0;
    if (db < 0) p = 1 - p;
    double damping = (r + 10000.0*p*(1-p) + feedback*p) / sqrt(l/c);
    addSvf(ch, tan(PI * hz / WING_SAMPLE_RATE), damping,
           1, damping * ((db > 0 ? peak : 1/peak) - 1), 0);
}

bool wing1084Prepare(Wing1084Plan *plan, unsigned channels,
                     const unsigned strips[], const Eq1084Settings settings[]) {
    if (channels < 1 || channels > WING1084_MAX_CHANNELS) return false;
    if (channels == 2 && strips[0] == strips[1]) return false;
    Wing1084Plan next = {0};
    next.channels = channels;
    for (unsigned i = 0; i < channels; ++i) {
        if (strips[i] >= WING_STRIPS) return false;
        Wing1084Channel *ch = &next.channel[i];
        const Eq1084Settings *s = &settings[i];
        Eq1084Settings post = *s;
        post.eqEnabled = false;
        if (!eq1084Configure(&ch->post, &post, WING_SAMPLE_RATE)) return false;
        ch->lane = strips[i] / WING_LANE_SLOTS;
        ch->offset = strips[i] % WING_LANE_SLOTS;
        if (s->eqEnabled && s->input != EQ1084_INPUT_OFF) {
            if (s->highPassHz || s->lowPassHz) addRealPoles(ch, s->highPassHz, s->lowPassHz);
            if (s->highPassHz) addSvf(ch, tan(PI*s->highPassHz/WING_SAMPLE_RATE), 1, 1, -1, -1);
            if (s->lowPassHz) addSvf(ch, tan(PI*s->lowPassHz/WING_SAMPLE_RATE), 1, 0, 0, 1);
            addShelf(ch, false, s->lowHz, clampDb(s->lowDb, 16));
            addMid(ch, s->midHz, s->highQ, clampDb(s->midDb, s->highQ ? 18 : 12));
            addShelf(ch, true, s->highHz, clampDb(s->highDb, 16));
        }
        if (!ch->sections) add(ch, 1, 0, 0, 1, 0, 0); /* Minimum hardware cascade. */
    }
    *plan = next;
    return true;
}

void wing1084Tcb(volatile uint32_t tcb[WING1084_TCB_WORDS], unsigned sections,
                 uint32_t next, uint32_t coeff, uint32_t input, uint32_t output) {
    /* Table 3-20. The engine reads from IIRCTL2 toward CPIIR. Counts and
     * stride are in 32-bit words; one complete window wraps each buffer. */
    const uint32_t words[] = {
        next & 0x7ffffu, 2 * WING1084_VALUES * sections, 1, coeff,
        output, WING1084_SIGNAL_WORDS, 1, output,
        input, WING1084_SIGNAL_WORDS, 1, input,
        ((WING_BLOCK - 1u) << 14) | (sections - 1u)
    };
    for (unsigned i = 0; i < WING1084_TCB_WORDS; ++i) tcb[i] = words[i];
}

/* Block conversions run per sample on the SHARC, where binary64 is emulated:
 * use integer arithmetic only. Q4.28 has at most 31 significant bits, so the
 * 40-bit float is exact. */
static WingF40 q28Pack(int32_t q) {
    if (!q) return (WingF40){0, 0};
    uint32_t m = q < 0 ? 0u - (uint32_t)q : (uint32_t)q;
    unsigned top = 31; /* Normalize m to its leading one at bit 31. */
    if (!(m >> 16)) { m <<= 16; top -= 16; }
    if (!(m >> 24)) { m <<= 8; top -= 8; }
    if (!(m >> 28)) { m <<= 4; top -= 4; }
    if (!(m >> 30)) { m <<= 2; top -= 2; }
    if (!(m >> 31)) { m <<= 1; top -= 1; }
    unsigned biased = top + 99; /* 127 - 28 */
    return (WingF40){((biased & 1u) << 31) | (m & 0x7fffffffu),
                     (q < 0 ? 0x80u : 0u) | (biased >> 1)};
}

/* Round half away from zero and saturate, like the PCM path's binary64 code. */
static int32_t q28Unpack(WingF40 v) {
    unsigned exp = ((v.hi & 0x7fu) << 1) | (v.lo >> 31);
    uint32_t frac = v.lo & 0x7fffffffu, mag = 0xffffffffu;
    if (exp == 0 || (exp == 255 && frac)) return 0; /* Zero, flushed denormal, NaN */
    if (exp < 130) { /* (2^31 + frac) * 2^(exp - 130) */
        unsigned shift = 130 - exp;
        uint32_t halves = shift > 32 ? 0 : (0x80000000u | frac) >> (shift - 1);
        mag = (halves >> 1) + (halves & 1u);
    }
    if (v.hi & 0x80u) return mag >= 0x80000000u ? INT32_MIN : -(int32_t)mag;
    return mag >= 0x7fffffffu ? INT32_MAX : (int32_t)mag;
}

typedef union { float f; uint32_t u; } FloatBits;

/* binary32 is a 40-bit float with eight fewer fraction bits: round to nearest
 * even; the carry may reach the exponent or infinity, as in a cast. */
static float floatFromF40(WingF40 v) {
    unsigned exp = ((v.hi & 0x7fu) << 1) | (v.lo >> 31);
    uint32_t frac = v.lo & 0x7fffffffu;
    FloatBits b = {.u = 0};
    if (exp && !(exp == 255 && frac)) { /* NaN becomes zero, as in wingF40Unpack. */
        uint32_t rest = frac & 0xffu;
        b.u = (exp << 23) | (frac >> 8);
        if (exp != 255 && (rest > 0x80u || (rest == 0x80u && (b.u & 1u)))) ++b.u;
    }
    b.u |= (v.hi & 0x80u) << 24;
    return b.f;
}

static WingF40 f40FromFloat(float x) {
    FloatBits b = {.f = x};
    uint32_t exp = (b.u >> 23) & 0xffu;
    return (WingF40){((exp & 1u) << 31) | ((b.u & 0x7fffffu) << 8),
                     ((b.u >> 24) & 0x80u) | (exp >> 1)};
}

void wing1084Gather(const Wing1084Channel *ch, const Wing1084Block *block,
                    volatile WingF40 packed[WING_BLOCK]) {
    const int32_t *in = block->lane[ch->lane] + ch->offset;
    for (unsigned n = 0; n < WING_BLOCK; ++n)
        packed[n] = q28Pack(in[n*WING_LANE_SLOTS]);
}

void wing1084Scatter(Wing1084Channel *ch, const volatile WingF40 packed[WING_BLOCK],
                     Wing1084Block *block) {
    int32_t *out = block->lane[ch->lane] + ch->offset;
    if (ch->post.gain == 1.0f && ch->post.analogOutScale == 0.0f) {
        for (unsigned n = 0; n < WING_BLOCK; ++n) out[n*WING_LANE_SLOTS] = q28Unpack(packed[n]);
        return;
    }
    /* The post stage is per sample (no filters), so one block call matches. */
    float post[WING_BLOCK];
    for (unsigned n = 0; n < WING_BLOCK; ++n) post[n] = floatFromF40(packed[n]);
    eq1084Process(&ch->post, post, WING_BLOCK);
    for (unsigned n = 0; n < WING_BLOCK; ++n)
        out[n*WING_LANE_SLOTS] = q28Unpack(f40FromFloat(post[n]));
}
