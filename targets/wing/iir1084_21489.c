/* SPDX-License-Identifier: GPL-3.0-only */
#ifndef WING1084_TARGET
#error This is the opt-in ADSP-21489 bench backend, not the WING transport
#endif
#include <processor_include.h>
#include <limits.h>

#include "iir1084.h"

/* Hardware reference Table A-4, A-50, A-53. Leave CAI and SS clear so each
 * start consumes exactly one window and state stays in accelerator RAM. */
enum {
    PM_ACCEL_OFF = 1u << 16, PM_ACCEL_MASK = 3u << 17, PM_ACCEL_IIR = 1u << 17,
    CTL_ENABLE = 1u, CTL_DMA = 1u << 8, CTL_FLOAT40 = 1u << 12,
    STATUS_BUSY = 0x1fu, STATUS_DONE = 1u << 6, POLL_LIMIT = 100000u
};

typedef char PackedDmaValueIsTwoWords[sizeof(WingF40) * CHAR_BIT == 64 &&
                                     offsetof(WingF40, hi) * CHAR_BIT == 32 ? 1 : -1];

/* Normal-word DM SRAM only, not the accelerator's local memory or SDRAM. */
static volatile uint32_t tcb[WING1084_MAX_CHANNELS][WING1084_TCB_WORDS];
static volatile WingF40 coeff[WING1084_MAX_CHANNELS][WING1084_SECTIONS][WING1084_VALUES];
static volatile WingF40 input[WING1084_MAX_CHANNELS][WING_BLOCK];
static volatile WingF40 output[WING1084_MAX_CHANNELS][WING_BLOCK];
static Wing1084Plan plan;
static uint32_t control;
static bool ready, fault;

static bool inInternalSram(const volatile void *p, unsigned words) {
    /* ADSP-2148x data sheet, Table 5, normal-word SRAM ranges (end exclusive). */
    static const uint32_t ranges[][2] = {
        {0x92000u, 0x9e000u}, {0xb2000u, 0xbe000u},
        {0xc0000u, 0xc8000u}, {0xe0000u, 0xe8000u}
    };
    uint32_t first = (uint32_t)(uintptr_t)p;
    for (unsigned i = 0; i < 4; ++i)
        if (first >= ranges[i][0] && first < ranges[i][1] && words <= ranges[i][1] - first)
            return true;
    return false;
}

bool wing1084DmaStart(const Wing1084Plan *next) {
    if (fault || next->channels < 1 || next->channels > WING1084_MAX_CHANNELS) return false;
    for (unsigned i = 0; i < next->channels; ++i) {
        unsigned sections = next->channel[i].sections;
        if (!sections || sections > WING1084_SECTIONS ||
            !inInternalSram(&tcb[i][0], WING1084_TCB_WORDS) ||
            !inInternalSram(&coeff[i][0][0], 2 * WING1084_VALUES * sections) ||
            !inInternalSram(&input[i][0], WING1084_SIGNAL_WORDS) ||
            !inInternalSram(&output[i][0], WING1084_SIGNAL_WORDS)) return false;
    }

    *pPMCTL1 = (*pPMCTL1 & ~(PM_ACCEL_OFF | PM_ACCEL_MASK)) | PM_ACCEL_IIR;
    asm("nop; nop; nop; nop;"); /* PMCTL1 takes two PCLK to take effect. */
    *pIIRCTL1 = 0;
    (void)*pIIRDMASTAT; /* Drain any stale read-to-clear completion. */
    plan = *next;
    for (unsigned i = 0; i < plan.channels; ++i) {
        unsigned sections = plan.channel[i].sections;
        for (unsigned b = 0; b < sections; ++b)
            for (unsigned k = 0; k < WING1084_VALUES; ++k)
                coeff[i][b][k] = plan.channel[i].coeff[b][k];
        unsigned following = (i + 1 == plan.channels) ? 0 : i + 1;
        wing1084Tcb(tcb[i], sections,
                    (uint32_t)(uintptr_t)&tcb[following][WING1084_TCB_WORDS-1],
                    (uint32_t)(uintptr_t)&coeff[i][0][0],
                    (uint32_t)(uintptr_t)&input[i][0], (uint32_t)(uintptr_t)&output[i][0]);
    }
    *pCPIIR = (uint32_t)(uintptr_t)&tcb[0][WING1084_TCB_WORDS-1] & 0x7ffffu;
    control = CTL_ENABLE | CTL_FLOAT40 | ((plan.channels - 1u) << 1);
    ready = true;
    return true;
}

bool wing1084DmaBlock(Wing1084Block *block) {
    if (!ready || fault) return false;
    for (unsigned i = 0; i < plan.channels; ++i)
        wing1084Gather(&plan.channel[i], block, input[i]);

    /* Cold: EN loads coefficients and resets local state from D words. Warm:
     * EN stays set and toggling DMAEN starts the next window (ADI IIR FAQ). */
    *pIIRCTL1 = control | CTL_DMA;
    bool done = false;
    for (unsigned n = 0; n < POLL_LIMIT; ++n) {
        uint32_t status = *pIIRDMASTAT;
        if (status & STATUS_DONE) done = true;
        if (done && !(status & STATUS_BUSY)) {
            *pIIRCTL1 = control;
            for (unsigned i = 0; i < plan.channels; ++i)
                wing1084Scatter(&plan.channel[i], output[i], block);
            return true;
        }
    }
    *pIIRCTL1 = 0;
    fault = true;
    return false;
}
