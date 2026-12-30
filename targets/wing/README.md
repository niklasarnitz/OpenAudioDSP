# WING Compact T55 SHARC bring-up

Four ADSP-21489 targets share a SPORT/DMA driver. Assigned slots bypass
bit-exactly; unused slots on active TX lanes are zero. Unused DAI outputs are
high-Z. All four cores support Identify; DSP4 also supports Overdrive on its
first stereo pair. Startup bypass is bit-exact on every core.

## Paired audio link

Use the byte-identical [stock-direction TDM16 board profile](dsp_board_profile.json),
SHA-256 `1849b434f1c5a974d67a49795cff04ec26caa582a1336396ae022934aab9ee6a`
(OpenAudioFPGA `consoles/wing/profile-tdm16.json`). Stock supplied pin
directions, not the logical slot map. All four cores have a reset (A9 is
DSP3's) and a 25 MHz CLKIN. The FPGA is clock master: 48 kHz, 16 × 32-bit words per lane, 24.576 MHz BCLK, MSB first, signed
Q4.28. RX and TX clocks and FS must be phase-aligned; active-high FS spans
one BCLK, one BCLK before slot 0's MSB. RX uses DAI08/14; TX uses DAI04/18.
Linear slot = `16 × lane + slot`; SPORT lanes are ordered A before B.

| Core | Assigned slots |
| --- | --- |
| DSP1 / IC20 | 0–55 inputs, 56–63 FX returns |
| DSP2 / IC31 | 0–31 buses, 32–47 matrices, 48–49 mains |
| DSP3 / IC32 | 0–23 inputs, 24–31 FX returns |
| DSP4 / IC33 | 0–15 eight stereo FX pairs, L/R at `2p`/`2p+1` |

## WDSP v1 Identify (SS0)

The FPGA consumes the one-byte core selector. Keep select low while sending
the 40-byte DSP request and clocking 44 Identify reply bytes (24 for other
operations) plus eight extra polling bytes; scan for the reply magic after the
request. Use the paired controller's
10 kHz mode-0 setting and allow at least 1 ms deselected before the next transfer.
SPI pacing and turnaround are not qualified on hardware. SS1 is FPGA control.

| Bytes | Request | Bytes | Reply |
| --- | --- | --- | --- |
| 0–3 | `WDSP` | 0–3 | `WDSR` |
| 4–7 | nonce | 4–7 | ABI (`1`) |
| 8–11 | op (`0`), class (`0`), index (`0`), core (`1`–`4`) | 8–11 | echoed nonce |
| 12–35 | zero for Identify | 12–15 | core, status, SPORT flags, reserved (`0`) |
| 36–39 | CRC32 over bytes 0–35 | 16–19 | echoed request CRC32 |
| | | 20–23 | CRC32 over bytes 0–19 |
| | | 24–27 | Identify only: ABI minor (`1`) |
| | | 28–31 | fault cause |
| | | 32–35 | audio blocks processed (wraps at 2³²) |
| | | 36–39 | measured CCLK in Hz, `0` until measured |
| | | 40–43 | CRC32 over bytes 0–39 |

Multi-byte values are big-endian, CRC32 is IEEE. For core 1 and nonce
`18274691`, send `57445350 18274691 00000001`, six zero words, then
`b39c6643`. An armed reply is `57445352 00000001 18274691 01000100 b39c6643 69691c2a`.
Changing the nonce to `19274691` without recomputing the CRC yields no reply,
as do bad magic and wrong core. Other operations/addresses return status 1
(unsupported); Identify returns status 0 without writing any setting. Flags
are `1` for armed or `2` for a local fault; neither proves audio valid.
An Identify reply does not authorize raising FS, return-valid, or unmute.

ABI minor 1 appends bytes 24–43 to Identify only; bytes 0–23 are unchanged,
so a v1.0 host that reads 24 bytes still accepts the reply. A v1.1 host checks
the second CRC before using the block. Fault causes, valid once flags are `2`:
`1` deadline (the next TX block was not copied before DMA reached it, or the
loop woke more than one block late), `2` SPORT overflow/underflow (`DERR`),
`3` stall (once any lane or the lane 0 block interrupt moved, the other lanes
did not follow within 150,000 CCLK cycles). A faulted core disables its TX
pins and only answers WDSP until reset.

Blocks come from an interrupt after every RX lane 0 TCB, not from the
three-entry ring position, so a wrapped ring cannot pass as on time. With FS
idle nothing moves and the core stays armed with a constant block count; a
host that sees the count stop while FS runs must treat the core as stalled.
CCLK is the cycle count over 3000 blocks, one second at the FPGA's 48 kHz FS,
updated every second; it reads `0` until FS has run for one second. It is only
as accurate as FS. Before arming any SPORT the firmware programs the PLL for
the profile's 25 MHz CLKIN as the stock DSP code does (PMCTL PLLM 16, PLLD 2,
INDIV 0: 800 MHz VCO, 400 MHz CCLK), so a healthy core reports about
400,000,000 Hz; slave TX needs at least 393,216,000 Hz. The measurement
starts with the first block, after the PLL has locked.

## Local strip processing (DSP1–3)

Requires [OpenAudioDSP PR #1](https://github.com/OpenMixerProject/OpenAudioDSP/pull/1)
for the shared gate, four-band EQ and compressor kernels. Inputs, buses,
matrices and mains use gate → EQ → compressor; FX returns omit the gate.
Each strip owns its own state. RX uses the raw slot and TX returns that slot
pre-fader; FPGA routing, faders and summing remain outside the DSP. Startup
is bit-exact bypass, and parameters are for stopped bench use only (no WDSP
writes). DSP4 runs no strips. No WING stock effect models are included.

## Overdrive (DSP4, pair 0 only)

Use the same WDSP v1 frame with DSP4, class 5, index 0 and op `1` (Bypass) or
`2` (Set and enable). Set bytes 12–35 to six big-endian float32s in order:
linear pre-gain [1, 16], Q [−1, 0.999999], bias [−1, 1], input HPF [0, 1],
input LPF [0, 1], output LPF [0, 1]. The filter operands are coefficients, not
Hz. Send zero operands for Bypass. The audio thread commits a complete valid
command between blocks; status 2 means not armed/faulted and status 3 means
invalid operands. Pairs 1–7 always bypass. No stock effects or SDRAM are used.

The existing stereo Overdrive retains separate L/R histories. WING evaluates
its soft clip with a bounded reciprocal power to support Q near 1 without
the X32 approximation's integer overflow; the X32 path is unchanged.

## Build and safety

```sh
sh targets/wing/test-host.sh
python3 targets/wing/build.py --out <new-staging-directory>
```

Use CCES 2.12.1. The default gateway uses `elfloader-21489`; native CCES uses
`--cces-bin` and `elfloader`. The loader flags are `-bSPIHOST -fBINARY
-HostWidth 8` with `489_spi.dxe`. The build stages the four `.ldr`s, SHA256SUMS,
the board profile, and source/toolchain provenance. `--dxe-only` does not
generate loaders. `--sim` runs numerical block vectors on the ADSP-21371
simulator, not a 21489 peripheral model.

**Offline only: keep FS and return-valid disabled.** A loader digest identifies
bytes, not readiness. The firmware programs the PLL to 400 MHz CCLK from the
25 MHz CLKIN (`WING_CLKIN_HZ` in `profile.h`, checked against the profile by
`test-host.sh`) but not SDRAM. At 24.576 MHz BCLK, slave TX requires nominal
CCLK ≥393.216 MHz (ADSP-2148x Rev. H, pp. 23/36); with INDIV 0, CLKIN × PLLM
must not exceed half the 800 MHz VCO maximum, which 25 MHz × 16 meets exactly.
Qualify fitted speed grade, CLKIN tolerances, the PLL lock on hardware, CKRE=0
and complete board timing; do not use the older TDM32 profile. The DSP3 reset
on A9 is decoded from stock but not yet exercised on hardware.
Once qualified, measure every lane and verify the intended two-block latency
and DMA deadline on a muted setup before trusting audio. `wingSportArmed` only
indicates local configuration; it is not frame sync or a return-valid signal.
