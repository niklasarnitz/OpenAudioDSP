/* SPDX-License-Identifier: GPL-3.0-only */
#ifndef WING_IIR1084_H
#define WING_IIR1084_H

#include <stdint.h>
#include "openaudiodsp/eq1084.h"

#if WING_DSP != 1
#error The standalone 1084 channel-EQ bench uses the DSP1 slot layout
#endif
#include "profile.h"

enum {
    WING1084_MAX_CHANNELS = 2,
    WING1084_SECTIONS = 6, WING1084_TCB_WORDS = 13,
    WING1084_SIGNAL_WORDS = 2 * WING_BLOCK
};

typedef struct { uint32_t lo, hi; } WingF40;
enum { B0, B1, NEG_A1, B2, NEG_A2, D2, D1, WING1084_VALUES };

typedef struct {
    WingF40 coeff[WING1084_SECTIONS][WING1084_VALUES];
    unsigned sections, lane, offset;
    Eq1084 post; /* No SVF or poles: reuse only the baseline output stage. */
} Wing1084Channel;

typedef struct {
    Wing1084Channel channel[WING1084_MAX_CHANNELS];
    unsigned channels;
} Wing1084Plan;

/* Synthetic DSP1 window, in the same lane/frame/slot order as SPORT RX. */
typedef struct { int32_t lane[WING_RX_LANES][WING_LANE_WORDS]; } Wing1084Block;

WingF40 wingF40Pack(double value);
double wingF40Unpack(WingF40 value);

/* Pass one or two distinct zero-based DSP1 input strip indices (0..55), not
 * FX returns. Each settings[i] belongs to strips[i] and DMA channel i.
 * Success starts with zero history; invalid input leaves plan unchanged. */
bool wing1084Prepare(Wing1084Plan *plan, unsigned channels,
                     const unsigned strips[], const Eq1084Settings settings[]);

/* SHARC DMs are word addressed. next is the address of the next TCB's last
 * word; coeff/input/output are addresses of their first words. */
void wing1084Tcb(volatile uint32_t tcb[WING1084_TCB_WORDS], unsigned sections,
                 uint32_t next, uint32_t coeff, uint32_t input, uint32_t output);

void wing1084Gather(const Wing1084Channel *ch, const Wing1084Block *block,
                    volatile WingF40 packed[WING_BLOCK]);
void wing1084Scatter(Wing1084Channel *ch, const volatile WingF40 packed[WING_BLOCK],
                     Wing1084Block *block);

/* Standalone ADSP-21489 bench backend; owns the accelerator exclusively.
 * Start with a prepared plan, then process just the selected strips in place.
 * On failure no result is scattered; stop and reset the target to retry. */
bool wing1084DmaStart(const Wing1084Plan *plan);
bool wing1084DmaBlock(Wing1084Block *block);

#endif
