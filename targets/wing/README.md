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

## Standalone DSP1 1084 channel-EQ accelerator bench

This opt-in bench operates on synthetic blocks in the DSP1 input layout. It
is **not** built by `build.py`, does not configure SPORT or SRU, and does not
process live audio. [`audio.cpp`](audio.cpp) remains a bit-exact transport:
there is no per-channel mixer graph or runtime control protocol to enable
this EQ in production.

Call `wing1084Prepare(plan, channels, strips, settings)` with one or two
distinct zero-based DSP1 input strip indices (`0–55`; FX returns `56–63` are
not selectable). `settings[i]` and accelerator channel `i` belong to
`strips[i]`, with independent coefficients and history. Each window holds
16 frames at 48 kHz across four lanes. Strip `s` is read and written at
`block.lane[s / 16][frame * 16 + s % 16]`, so for example `{37, 5}` selects
lane 2 and lane 0 at the same offset, in that order. Only the selected strips
are changed; the other inputs and FX returns stay bit-identical. The current
hardware bench backend supports **at most two strips per window**, not all
56 at once.

[`iir1084.c`](iir1084.c) converts the [baseline 1084 SVF](../../src/mixer/eq1084.c)
transfer to normalized transposed DF-II sections, with at most six: one
section combining the cuts' two real poles, one second-order section per
cut, low shelf, mid, and high shelf. Only enabled sections are loaded; a flat
strip uses one identity section. Validation, polarity, gain and optional
output-stage saturation reuse the baseline (the latter three run on the core,
after filtering). Parameter-to-coefficient math mirrors the baseline in
binary64 **before** reducing precision; converting pre-rounded binary32
DF-II coefficients to 40-bit would not recover their lost precision. Keep
the mirrored filter design in sync if the baseline changes.

**Packing and descriptors.** Per the [ADSP-214xx Hardware Reference Rev. 1.1](https://www.analog.com/media/en/dsp-documentation/processor-manuals/ADSP-214xx_hwr_rev1.1.pdf),
pp. 7-66–7-74, each 40-bit float has a sign, 8-bit exponent, and 31 fraction
bits (32 significant bits). Round to nearest-even. Transfer bits 31:0 in the
first 32-bit word and bits 39:32 in the low byte of the second word; the
other 24 bits are not used (`+1` packs as `80000000 0000003f`). For each
biquad send `b0, b1, -a1, b2, -a2, d2, d1`, where the denominator is
`1 + a1 z⁻¹ + a2 z⁻²` and delays start at zero. The Q4.28 ingress words fit
exactly in 40-bit precision; egress rounds and saturates back to Q4.28.

[`iir1084_21489.c`](iir1084_21489.c) selects the accelerator using `PMCTL1`,
builds a circular chain of one 13-word TCB per selected strip (HRM Table 3-20),
and sets `CPIIR` to the first TCB's last word (low 19 address bits). Coefficients
and I/O live in normal-word on-chip SRAM; the TCB uses contiguous 32-bit words,
stride 1, and circular buffers of 32 words per strip per direction.
`IIRCTL1` selects 40-bit, round-to-nearest-even, one or two channels, and no
auto-iteration.
The first window loads coefficients and initial delays. The backend checks
all-channel completion and idle/writeback status before reading samples.
It keeps `IIR_EN` set and toggles `IIR_DMAEN` for consecutive windows, as
described in [ADI's save-state FAQ](https://ez.analog.com/dsp/sharc-processors/w/documents/5024/214xx-iir-accelerator---how-to-use-the-save-state-operation);
states stay local (`IIR_SS` clear). Re-preparing/restarting resets history.
A poll timeout latches failure without writing any filtered samples back.

**Calculated DMA budget** (6 biquads per selected strip, 16 samples, bytes are 8-bit octets):

| IIR transfer or storage | One strip | Two strips |
| --- | ---: | ---: |
| Packed input DMA read per window | 128 B | 256 B |
| Packed output DMA write per window | 128 B | 256 B |
| Data TCB load + 2 index writebacks per window | 40 + 8 B | 80 + 16 B |
| **Total DMA traffic per warm window** | **304 B** | **608 B** |
| Cold coefficient/delay payload read (5 + 2 values per section) | 336 B | 672 B |
| Cold coefficient TCB load (5 words; same backing descriptor) | 20 B | 40 B |
| **Total DMA traffic for first window incl. preload** | **660 B** | **1320 B** |
| TCB + packed coefficient/state + input/output buffer storage in use | 644 B | 1288 B |

There are 3,000 windows/s: sample payload alone is 0.768/1.536 MB/s; with
data TCB reloads and index writeback it is 0.912/1.824 MB/s (one/two strips).
Static DMA backing reserves both channels even for one strip (1,288 B,
excluding the software plan and fixture). Warm windows have no coefficient
reload or D-state DMA. With no conflicts, the sample reads/writes consume 64/32 PCLK
bus service cycles per strip (2/1 PCLK per 32-bit word); don't add them to the
pipelined HRM throughput estimate. The cold payload needs 168 PCLK of
read service per strip, plus the coefficient TCB load of 22 CCLK (11 PCLK)
per strip listed in HRM Table 3-32. These are preload components, not a
measured total cold-start latency.

The HRM warm-window estimate is `Σ (38 + 5*B*W)` PCLK, summed over the
selected strips, with `W = 16` and `B` the section count for each strip. At
six sections this is **518 / 1,036 PCLK for one / two strips**, or
**2.59 / 5.18 µs** at an example 200 MHz PCLK (400 MHz CCLK). This is an
accelerator estimate, not measured end-to-end latency or core load. The core
gathers and packs samples before launch, then busy-polls `IIRDMASTAT` until
completion and idle. Polling overlaps the DMA/accelerator interval and keeps
the calling core occupied; it is not free core time, nor another full DMA
interval to add to the estimate. Scatter, unpacking, and any post stage run
on the core after completion. The packing path uses integer conversion;
binary64 is used for coefficient preparation and test/reference math, not
per-sample packing on the DSP. Cold preload, register traffic and contention
can change the observed latency. These calculations do not establish a
speedup over the core SVF, a real-time deadline, or capacity beyond the bench.

**Verify.** From the OpenAudioDSP root:

```sh
sh targets/wing/test-iir1084-host.sh
```

The host test checks selection validation, exact packed words, RNE ties,
descriptor contents, and 40-bit versus padded-32 shelf DC response. It streams
1,792 windows, including identity at every input strip and filtered cases
with one strip or two strips on the same or different lanes. It checks
bit-identical bypass and unrelated slots (including FX returns) and compares
filtered samples with one reference SVF per strip (absolute tolerance `2e-5`
FS). The host runs a numerical DF-II model, not a peripheral simulator or a
cycle benchmark.

Build the separate bench DXE with native CCES 2.12.1 (`cc21k` on `PATH`):

```sh
out=$(mktemp -d)
for f in iir1084 iir1084_21489 iir1084_test; do
    cc21k -proc ADSP-21489 -si-revision any -g -O -double-size-64 \
        -DWING_DSP=1 -DWING1084_TARGET -I include -c "targets/wing/$f.c" -o "$out/$f.doj"
done
cc21k -proc ADSP-21489 -si-revision any -g -O -double-size-64 \
    -I include -c src/mixer/eq1084.c -o "$out/eq1084.doj"
cc21k -proc ADSP-21489 -si-revision any -double-size-64 \
    -map "$out/iir1084.map.xml" "$out"/*.doj -o "$out/iir1084.dxe"
```

Keep FS and return-valid disabled; load only via a muted bench/debugger.
Check the map for internal RAM placement, run the ADSP-21489 hardware
session, then halt after `wing1084TestDone == 1`. Require
`wing1084TestFailure == 0`, `wing1084TestWindows == 1792`, and
`wing1084TestMaxError < 2e-5`; a nonzero failure is a line number in
`iir1084_test.c`. Measure DMA start to observed completion/idle (including
the busy wait), and separately `wing1084DmaBlock` end to end, with the actual
clocks for first and subsequent windows with one and two strips. Compare
end-to-end core cost against the software SVF on equivalent data, and measure
under representative DMA contention before considering integration. **Silicon
DMA and timing are not yet verified**; the existing ADSP-21371 simulator does
not exercise this peripheral.
