/* SPDX-License-Identifier: GPL-3.0-only */
#ifndef WING_RUNTIME_H
#define WING_RUNTIME_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* WING_REPLY is the v1.0 reply; Identify appends the v1.1 status block. */
enum { WING_REQUEST = 40, WING_REPLY = 24, WING_IDENTIFY_REPLY = 44, WING_ARMED = 1, WING_FAULT = 2 };

/* Why the SPORT loop stopped; reported once flags is WING_FAULT. */
enum {
    WING_FAULT_NONE = 0,
    WING_FAULT_DEADLINE = 1, /* TX block not committed before DMA reached it */
    WING_FAULT_OVERFLOW = 2, /* SPORT RX overflow or TX underflow (DERR) */
    WING_FAULT_STALL = 3     /* a lane did not follow the others within the poll bound */
};

typedef struct {
    unsigned flags;        /* WING_ARMED or WING_FAULT */
    unsigned fault;        /* WING_FAULT_* */
    uint32_t blocks;       /* audio blocks processed, monotonic modulo 2^32 */
    uint32_t coreClockHz;  /* CCLK cycles per 3000 SPORT blocks (one second); 0 until measured */
} WingRuntimeState;

/* WDSP v1: input is the payload after the FPGA's SS0 selector byte. Returns the
 * reply length, or 0: a bad frame produces no reply and never reaches the audio code. */
int wingRuntimeRequest(const unsigned char req[WING_REQUEST], unsigned char reply[WING_IDENTIFY_REPLY],
                       const WingRuntimeState *state);

#if WING_DSP == 4
void wingAudioOverdrive(int enabled, float parameters[6]);
#endif

void wingRuntimeSpiInit(void);
void wingRuntimeSpiPoll(const WingRuntimeState *state);

#ifdef __cplusplus
}
#endif
#endif
