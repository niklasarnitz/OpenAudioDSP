# OpenAudioDSP

Shared SHARC audio processing for OpenMixerProject

## Bugs and Ideas

Please report Bugs or submit Ideas in our central [Ticketsystem](https://github.com/OpenMixerProject/Ticketsystem/issues)

## Layout
- `src/mixer`: channel processing, monitoring and delay processing (originally DSP1)
- `src/effects`: effects rack, individual effects, RTA (originally DSP2)
- `targets/x32/dsp1` and `targets/x32/dsp2`: CCES projects for the X32/M32 ADSP-21371

## 1084 Classic DSP model

[`eq1084.h`](include/openaudiodsp/eq1084.h) exposes an independent, GPL-3.0-only
C99 implementation of the documented AMS Neve 1084 Classic controls. It uses
public specifications and standard filter mathematics, not proprietary plugin
code, binaries or coefficients. X32 integrates it as an alternative channel
EQ. WING has a standalone IIR bench, not a live channel-EQ path.

| Control | Positions / range |
| --- | --- |
| Low shelf | Off, 35, 60, 110, 220 Hz; ±16 dB |
| Mid bell | Off, 360, 700, 1600, 3200, 4800, 7200 Hz; ±12 dB normal, ±18 dB Hi-Q |
| High shelf | Off, 10, 12, 16 kHz; ±16 dB |
| High pass | Off, 45, 70, 160, 360 Hz; third order |
| Low pass | Off, 6, 8, 10, 14, 18 kHz; third order |
| Input / polarity | Direct, line −10 to +20 dB, mic +20 to +80 dB (5 dB steps), mute; optional inversion |
| Output stage | Optional soft saturation (`analogEnabled`, off by default) |

Frequency detents and gain ranges follow the [AMS Neve 1073/1084 User Manual,
issue 5.1, pp. 8–9](https://www.ams-neve.com/wp-content/uploads/2021/08/1073_1084_user_manual_issue_5_1-1-.pdf).
The API uses the manual's nominal 360 Hz detent (the faceplate says 0.35 kHz),
and the Classic manual's cut detents rather than the conflicting
[product page](https://www.ams-neve.com/outboard/classic-range/1084-2).
The [AMS Neve GenesysControl manual, p. 10](https://www.ams-neve.com/wp-content/uploads/2021/12/genesyscontrol-plugin-user-manual.pdf)
specifies the mid gain limit in Hi-Q mode. The digital model bypasses all EQ
filters together, independently of gain, output stage and polarity, matching
the signal path in Neve block diagram EB20039.

**Mid curves.** The six curves are calculated, not measured. The [service
edition scans](https://medias.audiofanzine.com/files/neve-1073-1084-user-manual-issue5-478436.pdf#page=37)
contain Neve drawings EB20039, EH/10,036 and BA211/A (PDF pp. 37, 38 and 44).
The inductance and winding resistance use [Sowter's T1280 and T1530 replacement
specifications](https://www.sowter.co.uk/acatalog/E_A_Sowter_Ltd_EQ_INDUCTORS_6.html),
not measurements of original Marinair parts. The resonator is reduced to a
series RLC in an ideal feedback amplifier; the wiper, feedback resistors and
switched Hi-Q shunt set the damping. The 220 kΩ tap shunt is reduced to its
equivalent loss at the 1.6 kHz tap. Coil coupling, parasitics, transistor gain
and compensation are not modeled. At the pot endpoints the published dB limit
takes precedence over the ideal circuit's predicted peak. The model uses the
reduced circuit for damping but anchors the center to the manual detent (the
unadjusted reduced circuit would put the 4.8 kHz position near 5.19 kHz).
Neither the damping nor that discrepancy has been measured on original hardware.

No usable measured curves from an original AMS/Neve module were found. The
[Tape Op measurement](https://tapeop.com/reviews/gear/111/fuzzmeasure-4-signal-analysis-software)
concerns a BAE reproduction, not the original, and was not used for fitting.
The outer bands still use monotonic [Audio EQ Cookbook](https://www.w3.org/TR/audio-eq-cookbook/)
shelves and third-order Butterworth cuts (−3 dB at the detent, nominal 18 dB/octave
prototype). They are not circuit-derived curves. The model does not emulate
the measured response of the complete analog path with EQ out.

**Saturation.** The optional static output-stage model runs after the EQ and
before polarity inversion, including with EQ bypassed. 0 dBFS sine maps to
+24 dBu (model calibration); the soft knee begins at a +23 dBu equivalent peak
and approaches a +27 dBu equivalent ceiling (both modeling choices, not
hardware measurements). The weak cubic below the knee yields about 0.05% THD
at a +20 dBu equivalent sine, within Neve's ≤0.07% at +20 dBu into 600 Ω.
Neve specifies maximum output above +26 dBu, not the shape of the knee or the
harmonic balance. This deliberately cheap symmetric model adds odd harmonics
only: no transformer hysteresis, impedance, noise, or oversampling. Expect
aliasing when heavily driving high frequencies. It can output samples above
full scale; trim before PCM conversion. Mic/line sensitivity is a linear gain
feeding the output model, not separate nonlinear preamp stages.

**Experimental anti-alias build.** Define `EQ1084_EXPERIMENTAL_ANTIALIAS`
consistently in all translation units to try 2× oversampling of the nonlinear
residual with a symmetric 15-tap halfband. The linear signal is delayed, not
filtered. This costs 68 bytes of state per channel and adds seven samples of
delay when Analog is on (0.146 ms at 48 kHz); Analog off still has no delay.
There is no latency compensation for parallel paths or Analog toggles. At
48 kHz, a 15 kHz, −12 dBFS tone with the +16 dB HF shelf at 10 kHz produces
a 3 kHz spur at −55.68 dBc instead of −35.44 dBc. The wider alias spectrum
is not eliminated, and hard drive near Nyquist can exceed the original
curve's output level. In an isolated CCES ADSP-21371 simulation (48 kHz,
16 samples, all five filters on), the prototype cost 1,055 extra ticks per
channel at moderate drive, or about 1,500 under hot drive. With 40 channels
it already exceeded the nominal 88,000-cycle block budget before the rest of
the mixer. The option is not enabled in firmware builds.
Try it on the host with `CFLAGS='-O2 -DEQ1084_EXPERIMENTAL_ANTIALIAS' bash tests/host/run.sh`.

Compile `src/mixer/eq1084.c` with `include` on the include path and link the math
library. Call `eq1084Configure` at 44.1–96 kHz before processing, then
`eq1084Process` in place with one state per channel. Coefficients are computed
only on configuration. X32 preserves integrator history for stages that stay
active during an edit at the same sample rate. New stages, model changes and
rate changes start with fresh history. Switching is still immediate, not a
crossfade. The audio path skips disabled and zero-gain filters, is bit-exact in unity bypass,
and uses at most five second-order sections and two real poles (32 float
multiplications per sample, plus optional gain/saturation). No heap or
additional block latency. Run `sh tests/host/run.sh` for response, streaming
and distortion checks.

On X32, DSP1 offers the 1084 instead of the stock PEQ independently for each
of the 32 input and 8 aux channels. Both models operate between the same
PRE EQ and POST EQ taps; channel low-cut remains separate. No FX slot is used.
An `e` packet with channel 0–39 and index `n` uses these 12 float32 words:

```
eqIn, hiQ, hpHz, lpHz, lowHz, midHz, highHz, lowDb, midDb, highDb, analogIn, sampleRateHz
```

`eqIn=0` bypasses the filters but leaves the analog stage active if requested.
The DSP also accepts legacy `[0]` for true bypass and the legacy 11-word enabled
form (which uses the DSP's default rate). Update the control and DSP firmware
together for the new packet. The regular `e`/`e` packet selects the stock PEQ
again. Only channels with filters or the output stage enabled enter the 1084
loop. On the ADSP-21371 build, static 1084 data takes 9,932 octets for 40
channels: 7,844 for filter state, rates and active list, and 2,088 for the
update queue. This excludes code, stack, and linker padding. The queue holds
the newest packet per channel; DSP1 applies at most one packet after each
audio block, in round-robin order. A newer model selection or reset cancels
a pending 1084 edit. Changing one channel does not modify another channel's
coefficients or history.

In the CCES 2.12.1 ADSP-21371 simulator at 48 kHz with 16-sample blocks,
all five filter stages and saturation cost 33 / 1,385 / 10,870 / 54,230
EMUCLK ticks per block for 0 / 1 / 8 / 40 active channels. Enqueuing 40
packets took 3,402 ticks; the slowest single deferred update across the
tested loads took 3,948 ticks. These are isolated simulator timings, not
full-mixer or hardware deadline measurements. The 40-channel EQ alone
uses about 62% of the nominal 88,000 cycles per block at 264 MHz.

## Build for X32/M32
1. Install Analog Devices CrossCore Embedded Studio 2.12.1
2. Select `File` -> `Open Projects from File System ...`, open from `targets/x32` selecting `dsp1` and `dsp2`
   
   <img width="343" height="179" alt="image" src="https://github.com/user-attachments/assets/3f865e4f-5aa5-4bf5-aee6-7e193b846e35" />

3. Select **Release** and build both projects
4. Use `targets/x32/dsp1/Release/dsp1.ldr` and `targets/x32/dsp2/Release/dsp2.ldr`

## Target interface and WING port

Each target supplies its own `defines.h` and `version.h` through the include path.
The X32 profiles retain the existing graph, feature flags, channel indices, block
size, memory addresses, and SPI packet sizes. They are not universal defaults.

`src/mixer/audio_io.h` and `src/effects/audio_io.h` describe the block transport:

- The target owns the interleaved RX/TX words and SPORT DMA descriptors. Call
  `audioIoInit()` before `audioInit()` and before enabling audio interrupts.
- Preserve buffer placement/alignment and the completed-block handoff. The mixer
  selects the completed half via `bufferSwitch`; the effects rack advances
  `audioBufferOffset` by one block after processing.
- FPGA-facing X32 words are signed PCM; inter-DSP words contain **float bit
  patterns**, not PCM. Preserve that distinction when connecting another FPGA.
- The mixer calls `audioIoPublishMeters()` once per processed block. The X32
  implementation retains the original SPI meter layout and tap selection.
- The effects rack calls `audioIoBeginBlock()` after deinterleaving. The X32 uses
  it to reset its S/PDIF side-channel cursors; a target without those side channels
  can implement an empty function.
