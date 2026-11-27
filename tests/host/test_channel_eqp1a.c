/* SPDX-License-Identifier: GPL-3.0-only */
#include "channel_eqp1a.h"
#include "openaudiodsp/eqp1a.h"

#include <assert.h>
#include <math.h>
#include <string.h>

int main(void) {
    enum { first = 2, last = MAX_CHAN_FPGA - 1 };
    float samples[MAX_CHAN_FPGA][SAMPLES_IN_BUFFER];
    /* on, LF 60 Hz +10 dB boost / 8 dB atten, 10 kHz +6 dB peak, 10 kHz -4 dB shelf at 48 kHz */
    float wordsA[1 + EQP1A_COEFFS] = {1, 1.99629f, 0.00276f, 0.00553f, 9.0f, 4.24f,
                                      0.011f, 0.398f, 0.6005f, -0.3f, 0.2f, 0.4f, 0.8f, -0.25f, 0};
    float wordsB[1 + EQP1A_COEFFS];
    const float off[] = {0};
    Eqp1a refA, refB;

    memcpy(wordsB, wordsA, sizeof(wordsA));
    wordsB[1 + EQP1A_HF_MIX] = 0.0f;
    wordsB[1 + EQP1A_DRIVE] = 4e-10f; /* amplifier on, int32 sample scale */
    assert(!channelEqp1aConfigure(MAX_CHAN_FPGA, 1 + EQP1A_COEFFS, wordsA));
    assert(eqp1aConfigure(&refA, &wordsA[1], false));
    assert(eqp1aConfigure(&refB, &wordsB[1], false));

    for (int block = 0; block < 64; ++block) {
        if (block == 1) assert(channelEqp1aConfigure(first, 1 + EQP1A_COEFFS, wordsA));
        if (block == 2) assert(channelEqp1aConfigure(last, 1 + EQP1A_COEFFS, wordsB));
        if (block == 3) {
            /* a running channel glides to the new settings */
            wordsA[1 + EQP1A_LA_HIGH] = 0.0f;
            wordsA[1 + EQP1A_LA_DIRECT] = 1.0f;
            assert(channelEqp1aConfigure(first, 1 + EQP1A_COEFFS, wordsA));
            assert(eqp1aConfigure(&refA, &wordsA[1], true));
        }
        if (block == 4) {
            float unstable[1 + EQP1A_COEFFS];
            memcpy(unstable, wordsB, sizeof(unstable));
            unstable[1 + EQP1A_HF_A2] = 1.5f;
            assert(!channelEqp1aConfigure(last, 1 + EQP1A_COEFFS, unstable));
            assert(!channelEqp1aConfigure(last, EQP1A_COEFFS, wordsB));
        }
        if (block == 40) assert(channelEqp1aConfigure(first, 1, off));
        if (block == 50) channelEqp1aDisable(last); /* stock PEQ or 1084 selected again */

        float expectA[SAMPLES_IN_BUFFER], expectB[SAMPLES_IN_BUFFER];
        for (int n = 0; n < SAMPLES_IN_BUFFER; ++n) {
            expectA[n] = samples[first][n] = ((n * 7 + block) % 13 - 6) * 1e8f;
            expectB[n] = samples[last][n] = ((n * 3 + block) % 17 - 8) * 2e8f;
            samples[first + 1][n] = -0.0f;
        }
        if (block >= 1 && block < 40) eqp1aProcess(&refA, expectA, SAMPLES_IN_BUFFER);
        if (block >= 2 && block < 50) eqp1aProcess(&refB, expectB, SAMPLES_IN_BUFFER);
        channelEqp1aProcess(samples);
        for (int n = 0; n < SAMPLES_IN_BUFFER; ++n) {
            assert(samples[first][n] == expectA[n]);
            assert(samples[last][n] == expectB[n]);
            assert(samples[first + 1][n] == 0 && signbit(samples[first + 1][n]));
        }
    }
    return 0;
}
