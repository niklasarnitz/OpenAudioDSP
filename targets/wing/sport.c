/* SPDX-License-Identifier: GPL-3.0-only */
#include <processor_include.h>
#include <sru.h>
#include <sys/platform.h>
#include <services/int/adi_int.h>
#define DO_CYCLE_COUNTS
#include <cycle_count.h>
#include <stdint.h>
#include <string.h>

#include "audio.h"
#include "runtime.h"

#define RING 3
#define CP_ADDRESS 0x7ffffu
#define PCI (1u << 19) /* chain pointer: interrupt after each TCB */
#define DERR (DERR_A | DERR_B)
/* One second of 16-frame blocks at 48 kHz: the CCLK cycles over it are its Hz. */
#define CLOCK_BLOCKS (WING_SAMPLE_RATE / WING_BLOCK)
/* Bound for the other lanes to follow lane 0, and for a block once any lane
 * moved: one block period at the 21489's 450 MHz maximum CCLK, longer if slower. */
#define STALL_CYCLES (450000000u / CLOCK_BLOCKS)

/* Each SPORT DMA engine fetches the four words backwards, starting at II. */
typedef struct {
    uint32_t next, count, modify, index;
} Tcb;

static WingRxBlock rx[RING];
static WingTxBlock tx[RING], render;
static Tcb rxTcb[RING][WING_RX_LANES], txTcb[RING][WING_TX_LANES];
volatile uint32_t wingSportArmed, wingAudioBlocks, wingAudioFault;
/* Completed RX lane 0 TCBs. Unlike the ring position, it cannot alias a wrap. */
static volatile uint32_t dmaBlocks, coreClockHz;
static cycle_t clockStart;
static WingRuntimeState state = {0, WING_FAULT_NONE, 0, 0};

#define CLEAR_PIN(n) SRU(LOW, PBEN##n##_I)
#define CLOCK_ROUTE(s, clk, fs) \
    SRU(DAI_PB##clk##_O, SPORT##s##_CLK_I); SRU(DAI_PB##fs##_O, SPORT##s##_FS_I);
#define CLOCKS(s, clk, fs) CLOCK_ROUTE(s, clk, fs)
#define RX(s, ab, p) SRU(DAI_PB##p##_O, SPORT##s##_D##ab##_I);
#define TX(s, ab, p) SRU(SPORT##s##_D##ab##_O, DAI_PB##p##_I);

static volatile unsigned int *const ctl[] = {
    pSPCTL0, pSPCTL1, pSPCTL2, pSPCTL3, pSPCTL4, pSPCTL5, pSPCTL6, pSPCTL7
};
static volatile unsigned int *const mctl[] = {
    pSPMCTL0, pSPMCTL1, pSPMCTL2, pSPMCTL3, pSPMCTL4, pSPMCTL5, pSPMCTL6, pSPMCTL7
};
static volatile unsigned int *const select[] = {
    pMT0CS0, pMR1CS0, pMT2CS0, pMR3CS0, pMT4CS0, pMR5CS0, pMT6CS0, pMR7CS0
};
static volatile unsigned int *const compand[] = {
    pMT0CCS0, pMR1CCS0, pMT2CCS0, pMR3CCS0, pMT4CCS0, pMR5CCS0, pMT6CCS0, pMR7CCS0
};
#define CP_SINGLE(s,a) pCPSP##s##A,
#define CP_DUAL(s,a,b) CP_SINGLE(s,a) pCPSP##s##B,
static volatile unsigned int *const rxCp[] = { WING_RX_PORTS(CP_DUAL, CP_SINGLE) };
static volatile unsigned int *const txCp[] = { WING_TX_PORTS(CP_DUAL, CP_SINGLE) };

static uint32_t chain(const Tcb *tcb) {
    return (uint32_t)&tcb->index & CP_ADDRESS;
}

/* interrupt != 0 requests a SPORT interrupt after every TCB of lane 0. */
static void makeRing(int lanes, Tcb tcb[RING][lanes], int32_t buffers[RING][lanes][WING_LANE_WORDS],
                     volatile unsigned int *const cp[], int interrupt) {
    for (int block = 0; block < RING; ++block) {
        int next = (block + 1) % RING;
        for (int lane = 0; lane < lanes; ++lane) {
            tcb[block][lane].next = chain(&tcb[next][lane]) | (interrupt && lane == 0 ? PCI : 0);
            tcb[block][lane].count = WING_LANE_WORDS;
            tcb[block][lane].modify = 1;
            tcb[block][lane].index = (uint32_t)&buffers[block][lane][0];
        }
    }
    for (int lane = 0; lane < lanes; ++lane)
        *cp[lane] = chain(&tcb[0][lane]) | (interrupt && lane == 0 ? PCI : 0);
}

/* RX lane 0 is SPORT0 on every core; SP0I is on P6I by default. */
static void blockDone(uint32_t iid, void *arg) {
    (void)iid; (void)arg;
    const uint32_t n = ++dmaBlocks;
    if (n == 1) {
        START_CYCLE_COUNT(clockStart);
    } else if ((n - 1) % CLOCK_BLOCKS == 0) {
        uint32_t cycles;
        STOP_CYCLE_COUNT(cycles, clockStart);
        START_CYCLE_COUNT(clockStart);
        coreClockHz = cycles;
    }
}

static void configureSport(int sport, int dual, unsigned direction) {
    // MT/MR names are indexed by port, not by the programmed direction.
    *select[sport] = (1u << WING_LANE_SLOTS) - 1;
    *compand[sport] = 0;
    *mctl[sport] = NCH15 | MFD1 | MCEA | (dual ? MCEB : 0);
    // Stock edge/delay with reduced slot count: external clocks/FS, CKRE clear, no SPEN bits.
    *ctl[sport] = direction | SLEN32 | FSR | SDEN_A | SCHEN_A | (dual ? SDEN_B | SCHEN_B : 0);
}

static void enableTx(int enable) {
#define ENABLE_SINGLE(s,a) if (enable) { SRU(HIGH, PBEN##a##_I); } else { SRU(LOW, PBEN##a##_I); }
#define ENABLE_DUAL(s,a,b) ENABLE_SINGLE(s,a) ENABLE_SINGLE(s,b)
    WING_TX_PORTS(ENABLE_DUAL, ENABLE_SINGLE)
#undef ENABLE_SINGLE
#undef ENABLE_DUAL
}

static void armSport(void) {
    for (int s = 0; s < 8; ++s) {
        *ctl[s] = 0;
        *mctl[s] = 0;
    }
    CLEAR_PIN(01); CLEAR_PIN(02); CLEAR_PIN(03); CLEAR_PIN(04); CLEAR_PIN(05);
    CLEAR_PIN(06); CLEAR_PIN(07); CLEAR_PIN(08); CLEAR_PIN(09); CLEAR_PIN(10);
    CLEAR_PIN(11); CLEAR_PIN(12); CLEAR_PIN(13); CLEAR_PIN(14); CLEAR_PIN(15);
    CLEAR_PIN(16); CLEAR_PIN(17); CLEAR_PIN(18); CLEAR_PIN(19); CLEAR_PIN(20);
    makeRing(WING_RX_LANES, rxTcb, rx, rxCp, 1);
    makeRing(WING_TX_LANES, txTcb, tx, txCp, 0);
    adi_int_InstallHandler(ADI_CID_P6I, blockDone, 0, true);

#define ARM_RX_SINGLE(s,a) CLOCKS(s, WING_RX_CLOCK, WING_RX_FS) RX(s,A,a) configureSport(s, 0, 0);
#define ARM_RX_DUAL(s,a,b) CLOCKS(s, WING_RX_CLOCK, WING_RX_FS) RX(s,A,a) RX(s,B,b) configureSport(s, 1, 0);
#define ARM_TX_SINGLE(s,a) CLOCKS(s, WING_TX_CLOCK, WING_TX_FS) TX(s,A,a) configureSport(s, 0, SPTRAN);
#define ARM_TX_DUAL(s,a,b) CLOCKS(s, WING_TX_CLOCK, WING_TX_FS) TX(s,A,a) TX(s,B,b) configureSport(s, 1, SPTRAN);
    WING_RX_PORTS(ARM_RX_DUAL, ARM_RX_SINGLE)
    WING_TX_PORTS(ARM_TX_DUAL, ARM_TX_SINGLE)
    enableTx(1);
    wingSportArmed = 1;
}

/* While DMA operates on block b it has already fetched b's TCB and CPSP
 * holds the address of b+1. Wait for every lane, not just a master lane.
 * FPGA must keep FS idle until all SPORTs are armed and hold it continuous
 * thereafter. No claim of electrical/frame sync is made by this poll. */
static int lanesAt(int nextTcb) {
    int at = 0;
    for (int lane = 0; lane < WING_RX_LANES; ++lane)
        at += (*rxCp[lane] & CP_ADDRESS) == chain(&rxTcb[nextTcb][lane]);
    for (int lane = 0; lane < WING_TX_LANES; ++lane)
        at += (*txCp[lane] & CP_ADDRESS) == chain(&txTcb[nextTcb][lane]);
    return at;
}

static int sportError(void) {
#define DERR_SINGLE(s,a) | (*ctl[s] & DERR)
#define DERR_DUAL(s,a,b) DERR_SINGLE(s,a)
    return 0 WING_RX_PORTS(DERR_DUAL, DERR_SINGLE) WING_TX_PORTS(DERR_DUAL, DERR_SINGLE);
#undef DERR_SINGLE
#undef DERR_DUAL
}

static void poll(void) {
    state.blocks = wingAudioBlocks;
    state.coreClockHz = coreClockHz;
    wingRuntimeSpiPoll(&state);
}

static void fault(unsigned cause) {
    enableTx(0);
    wingAudioFault = cause;
    state.flags = WING_FAULT;
    state.fault = cause;
    for (;;) poll(); // report the fault until external reset
}

static void wait(int cycles) {
    for (int i = 0; i < cycles; ++i) asm volatile("nop;");
}

/* CCLK = 2 x PLLM x CLKIN / PLLD = WING_CCLK_HZ, whatever CLK_CFG1-0 selected
 * for reset. Program the stock input image's final PMCTL (0x8c100-0x8c127):
 * PLLM 16, PLLD 2, INDIV 0, SDCKR 3. ADI EE-290 approach 2: change the
 * multiplier and INDIV only in bypass, where the core runs at CLKIN, and wait
 * 4096 cycles there for lock; load PLLD with DIVEN in a later write than
 * PLLBP, then wait 16 CCLK. SDRAM is unused; SDCKR 3 keeps its clock where
 * stock has it. */
static void programPll(void) {
    uint32_t pmctl = (*pPMCTL & ~(PLLM63 | PLLD16 | INDIV | DIVEN | PLLBP | SDCKR3_5 | SDCKR4)) |
                     PLLM16 | PLLD2 | SDCKR3;
    *pPMCTL = pmctl | PLLBP;
    wait(4096);
    *pPMCTL = pmctl;
    wait(1);
    *pPMCTL = pmctl | DIVEN;
    wait(16);
}

int main(void) {
    // Before any SPORT runs: blockDone's CCLK measurement starts at the first block.
    programPll();
    armSport();
    state.flags = WING_ARMED;
    wingRuntimeSpiInit();
    // done counts blocks modulo 2^32; block is its ring index (2^32 is not a multiple of 3).
    for (uint32_t done = 0, block = 0; ; ++done, block = (block + 1) % RING) {
        const int nextTcb = (block + 2) % RING;
        const int lanes = WING_RX_LANES + WING_TX_LANES;
        // Wait for lane 0 to finish block `done` and every lane to start the next.
        // With FS idle nothing moves; once anything moved, the rest is bounded.
        cycle_t waitStart;
        int waiting = 0;
        for (;;) {
            const int at = lanesAt(nextTcb), finished = dmaBlocks - done != 0;
            if (at == lanes && finished) break;
            if (at || finished) {
                if (!waiting) {
                    START_CYCLE_COUNT(waitStart);
                    waiting = 1;
                } else {
                    uint32_t waited;
                    STOP_CYCLE_COUNT(waited, waitStart);
                    if (waited > STALL_CYCLES) fault(WING_FAULT_STALL);
                }
            }
            poll();
        }
        if (dmaBlocks - done != 1) fault(WING_FAULT_DEADLINE); // more than one block late
        wingAudioProcess((const int32_t (*)[WING_LANE_WORDS])rx[block], render);
        memcpy(tx[nextTcb], render, sizeof(render));
        // After the copy: DMA must still be in block done + 1 on every lane.
        if (dmaBlocks - done != 1 || lanesAt(nextTcb) != lanes) fault(WING_FAULT_DEADLINE);
        if (sportError()) fault(WING_FAULT_OVERFLOW);
        ++wingAudioBlocks;
    }
}
