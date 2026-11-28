/* SPDX-License-Identifier: GPL-3.0-only */
#include "audio.h"
#include "runtime.h"
#include <string.h>

#if WING_DSP != 4
#include "openaudiodsp/compressor.h"
#include "openaudiodsp/gate.h"
extern sGate wingGates[];
extern bool wingEqEnabled[];
extern unsigned char wingCompEnabled[];
extern sCompressor wingCompressor[];
extern float pm wingEqCoefficients[];
#endif

static WingRxBlock rx;
static WingTxBlock tx;
extern "C" {
volatile int wing_test_result[4]; // checks, failures, target, sample rate
void wing_test_done(void);
}

void wing_test_done(void) {
    wing_test_result[3] = WING_SAMPLE_RATE;
}

static void (*volatile finish)(void) = wing_test_done;

static void check(bool condition) {
    ++wing_test_result[0];
    if (!condition) ++wing_test_result[1];
}

static int32_t &word(int32_t block[][WING_LANE_WORDS], int slot, int frame) {
    // Use the agreed wire stride, independent of the audio implementation.
    return block[slot / 16][frame * 16 + slot % 16];
}

static void be32(unsigned char *dst, uint32_t value) {
    for (int i = 0; i < 4; ++i) dst[i] = (value >> (24 - 8 * i)) & 255;
}

static WingRuntimeState state(unsigned flags, unsigned fault = WING_FAULT_NONE,
                              uint32_t blocks = 0, uint32_t clock = 0) {
    WingRuntimeState s = {flags, fault, blocks, clock};
    return s;
}

static void identify() {
    // Independent CRC fixtures from zlib.crc32 over big-endian frames.
    const uint32_t requestCrc[] = {0xb39c6643, 0x8671d010, 0x23fa401e, 0xedaabcb6};
    const uint32_t replyCrc[] = {0x69691c2a, 0xc1d459d9, 0x0c52e30c, 0x9cbdd8fb};
    const uint32_t armedCrc[] = {0x2d184887, 0xaee58879, 0x98aae356, 0x194381f2};
    const uint32_t faultReplyCrc[] = {0xeffd6e84, 0x47402b77, 0x8ac691a2, 0x1a29aa55};
    const uint32_t faultCrc[] = {0x425a80b1, 0xc1a7404f, 0xf7e82b60, 0x760149c4};
    const int core = WING_DSP - 1;
    unsigned char req[WING_REQUEST] = {0x57, 0x44, 0x53, 0x50, 0x18, 0x27, 0x46, 0x91};
    unsigned char reply[WING_IDENTIFY_REPLY];
    unsigned char expected[WING_IDENTIFY_REPLY] = {
        0x57, 0x44, 0x53, 0x52, 0, 0, 0, 1, 0x18, 0x27, 0x46, 0x91, WING_DSP, 0, 1, 0
    };
    WingRuntimeState armed = state(WING_ARMED);
    req[11] = WING_DSP % 4 + 1;
    be32(req + 36, requestCrc[req[11] - 1]);
    check(!wingRuntimeRequest(req, reply, &armed)); // valid CRC, wrong core
    req[11] = WING_DSP;
    be32(req + 36, requestCrc[core]);
    req[4] ^= 1;
    check(!wingRuntimeRequest(req, reply, &armed));
    req[4] ^= 1;
    // Bytes 0-23 are the unchanged v1.0 reply; v1.1 appends minor, fault, blocks, CCLK, CRC.
    be32(expected + 16, requestCrc[core]);
    be32(expected + 20, replyCrc[core]);
    be32(expected + 24, 1);
    be32(expected + 40, armedCrc[core]);
    check(wingRuntimeRequest(req, reply, &armed) == WING_IDENTIFY_REPLY &&
          memcmp(reply, expected, sizeof(reply)) == 0);

    WingRuntimeState stalled = state(WING_FAULT, WING_FAULT_STALL, 0x01020304, 400000000);
    expected[14] = WING_FAULT;
    be32(expected + 20, faultReplyCrc[core]);
    be32(expected + 28, WING_FAULT_STALL);
    be32(expected + 32, 0x01020304);
    be32(expected + 36, 400000000); // WING_CCLK_HZ
    be32(expected + 40, faultCrc[core]);
    check(wingRuntimeRequest(req, reply, &stalled) == WING_IDENTIFY_REPLY &&
          memcmp(reply, expected, sizeof(reply)) == 0);

    WingRuntimeState off = state(0);
    check(wingRuntimeRequest(req, reply, &off) && reply[13] == 0 && reply[14] == 0);
}

#if WING_DSP == 4
static void command(unsigned op, unsigned pair, uint32_t gain, uint32_t q, uint32_t outputFilter,
                    uint32_t requestCrc, unsigned flags, unsigned status, uint32_t replyCrc) {
    unsigned char req[WING_REQUEST] = {0x57, 0x44, 0x53, 0x50, 0x18, 0x27, 0x46, 0x91};
    unsigned char reply[WING_IDENTIFY_REPLY];
    unsigned char expected[WING_REPLY] = {0x57, 0x44, 0x53, 0x52, 0, 0, 0, 1, 0x18, 0x27, 0x46, 0x91, 4};
    WingRuntimeState current = state(flags);
    req[8] = op; req[9] = 5; req[10] = pair; req[11] = 4;
    be32(req + 12, gain);
    be32(req + 16, q);
    be32(req + 24, op == 2 ? 0x3f800000 : 0);
    be32(req + 28, op == 2 ? 0x3f800000 : 0);
    be32(req + 32, outputFilter);
    be32(req + 36, requestCrc);
    expected[13] = status; expected[14] = flags;
    be32(expected + 16, requestCrc);
    be32(expected + 20, replyCrc);
    check(wingRuntimeRequest(req, reply, &current) == WING_REPLY && memcmp(reply, expected, sizeof(expected)) == 0);
}

static void overdrive() {
    const uint32_t one = 0x3f800000, two = 0x40000000, four = 0x40800000, sixteen = 0x41800000;
    for (int n = 0; n < 16; ++n) {
        word(rx, 0, n) = 0x04000000;  // left +0.25
        word(rx, 1, n) = -0x02000000; // right -0.125
    }
    command(2, 0, two, 0, one, 0x4b0a0883, 0, 2, 0xa71cae51);
    command(2, 0, two, 0, one, 0x4b0a0883, WING_FAULT, 2, 0xead40f5a);
    wingAudioProcess(rx, tx);
    check(word(tx, 0, 0) == word(rx, 0, 0) && word(tx, 1, 15) == word(rx, 1, 15));

    // At maximum Q, the reciprocal soft clip underflows cleanly from reset.
    command(2, 0, four, 0x3f7fffef, one, 0x63fdff86, WING_ARMED, 0, 0x05450dac);
    wingAudioProcess(rx, tx);
    check(word(tx, 0, 0) == 0 && word(tx, 1, 15) == 0);
    command(2, 0, two, 0, one, 0x4b0a0883, WING_ARMED, 0, 0xfbdf6cdd);
    wingAudioProcess(rx, tx);
    // At Q=0, soft clip is x/(1+|x|), followed by the DC blocker.
    check(word(tx, 0, 0) > 0x05400000 && word(tx, 0, 0) < 0x05600000);
    check(word(tx, 1, 0) < -0x03200000 && word(tx, 1, 0) > -0x03400000);

    // Reject the last operand even though the first operand is a valid new gain.
    command(2, 0, sixteen, 0, 0x7fc00000, 0x2a358a39, WING_ARMED, 3, 0x449be4d0);
    command(2, 1, sixteen, 0, one, 0x26a6f953, WING_ARMED, 1, 0xcff2ee9b);
    wingAudioProcess(rx, tx);
    check(word(tx, 0, 0) > 0x05100000 && word(tx, 0, 0) < 0x05400000);

    command(2, 0, four, 0, one, 0x409e3ae3, WING_ARMED, 0, 0x7606ced9);
    wingAudioProcess(rx, tx);
    check(word(tx, 0, 0) > 0x07c00000 && word(tx, 1, 0) < -0x05000000);
    for (int slot = 2; slot < 16; ++slot)
        for (int n = 0; n < 16; ++n) check(word(tx, slot, n) == word(rx, slot, n));
    for (int slot = 16; slot < 32; ++slot)
        for (int n = 0; n < 16; ++n) check(word(tx, slot, n) == 0);
    command(1, 0, 0, 0, 0, 0xe3d231af, WING_ARMED, 0, 0xccc6d8e6);
    wingAudioProcess(rx, tx);
    for (int slot = 0; slot < 2; ++slot)
        for (int n = 0; n < 16; ++n) check(word(tx, slot, n) == word(rx, slot, n));
}
#endif

int main(void) {
    const int used = WING_DSP == 4 ? 16 : WING_DSP == 3 ? 32 : WING_DSP == 2 ? 50 : 64;
    for (int slot = 0; slot < WING_RX_LANES * 16; ++slot)
        for (int n = 0; n < 16; ++n)
            word(rx, slot, n) = ((slot + 3) * 175493 + n * 3571) * (n % 2 ? -1 : 1);
    word(rx, 0, 0) = INT32_MAX;
    word(rx, used - 1, 15) = INT32_MIN;
    for (int slot = 0; slot < WING_TX_LANES * 16; ++slot)
        for (int n = 0; n < 16; ++n) word(tx, slot, n) = -18;

    identify();
    wingAudioProcess(rx, tx);
    for (int slot = 0; slot < WING_TX_LANES * 16; ++slot)
        for (int n = 0; n < 16; ++n)
            check(word(tx, slot, n) == (slot < used ? word(rx, slot, n) : 0));

#if WING_DSP != 4
    const int gate = WING_DSP == 1 ? 55 : WING_DSP == 2 ? 49 : 23;
    const int comp = 15;
    const int fxReturn = gate + 1;
    wingGates[gate].value_detector = OPENAUDIODSP_GATE_RMS;
    wingGates[gate].value_threshold_sq = 0.25f;
    wingGates[gate].value_coeff_attack = 1.0f;
    wingGates[gate].value_coeff_release = 1.0f;
    wingGates[gate].value_hold_ticks = 1;
    wingCompEnabled[comp] = COMPRESSOR_MODE_PROCESS;
    wingCompressor[comp].value_makeup = 0.5f;
    wingCompressor[comp].value_coeff_release = 1.0f;
    for (int n = 0; n < 16; ++n) {
        word(rx, gate, n) = 0x02000000;
        word(rx, comp, n) = -0x0c000000;
    }
#if !defined(WING_TEST_HOST)
    // Adjacent to compressor, but across a lane boundary. Use real ADI EQ.
    const int eq = 16;
    wingEqEnabled[eq] = true;
    wingEqCoefficients[20 * eq] = 0.5f;
    wingEqCoefficients[20 * eq + 1] = 1.0f;
    wingEqCoefficients[20 * eq + 10] = 1.0f;
    wingEqCoefficients[20 * eq + 11] = 1.0f;
    for (int n = 0; n < 16; ++n) word(rx, eq, n) = (n - 5) * 0x01000000;
#endif
    if (WING_DSP != 2) {
        wingCompEnabled[fxReturn] = COMPRESSOR_MODE_PROCESS;
        wingCompressor[fxReturn].value_makeup = 0.25f;
        wingCompressor[fxReturn].value_coeff_release = 1.0f;
        for (int n = 0; n < 16; ++n) word(rx, fxReturn, n) = 0x08000000;
    }
    wingAudioProcess(rx, tx);
    for (int n = 0; n < 16; ++n) {
        check(word(tx, gate, n) == 0);
        check(word(tx, comp, n) == -0x06000000);
        check(word(tx, gate - 1, n) == word(rx, gate - 1, n));
#if !defined(WING_TEST_HOST)
        check(word(tx, eq, n) == (n - 5) * 0x00800000);
#endif
        if (WING_DSP != 2) check(word(tx, fxReturn, n) == 0x02000000);
    }
    for (int n = 0; n < 16; ++n) word(rx, gate, n) = 0x10000000;
    wingAudioProcess(rx, tx);
    for (int n = 0; n < 16; ++n) word(rx, gate, n) = 0x02000000;
    wingAudioProcess(rx, tx);
    check(word(tx, gate, 15) == 0x02000000); // holds the previous block's open envelope
    wingAudioProcess(rx, tx);
    check(word(tx, gate, 0) == 0);
#else
    overdrive();
#endif

    wing_test_result[2] = WING_DSP;
    wing_test_result[3] = WING_SAMPLE_RATE;
    finish();
    return wing_test_result[1] != 0;
}
