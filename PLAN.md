# Plan: Juno-style dual DCO on an STM32F103

## Concept

Each oscillator follows the Juno-106 DCO, as explained in
[The design of the Juno DCO](https://blog.thea.codes/the-design-of-the-juno-dco/) and built in
[Castor & Pollux](https://github.com/wntrblm/Castor_and_Pollux) (C&P):

- A **timer** sets the pitch. At the start of each period it outputs a short pulse that discharges
  the integrator capacitor (ramp reset).
- An **op-amp integrator** charges that capacitor from a **charge voltage**. For the ramp amplitude
  to stay constant, the charge voltage must be proportional to the frequency
  (amplitude = V_charge / (R·C·f)). An **MCP4728** DAC provides it.
- The **pulse wave** and the **sub-oscillator** come straight from the same timer, as more channels.
  This replaces the Juno's comparator and its 4013 flip-flop.

```
                      ┌─ CH: reset pulse (1.5 µs) ──► discharge switch ─┐
Pitch CV ─► ADC ─► pitch math ─► timer (72 MHz, PSC + ARR)              ▼
 knobs  ─►      (LUT, cal)       ├─ CH: PWM, CCR = duty·N ──► PULSE    integrator ──► SAW
                    │            └─ CH: toggle at CNT=0 ────► SUB (f/2)  ▲
                    └─► charge code ∝ f ─► MCP4728 (I2C) ───(R)──────────┘
```

## Hardware decisions

| Item | Choice | Why |
|---|---|---|
| MCU | WeAct Blue Pill v1.1 (STM32F103C8, 72 MHz) | Board on hand. Check whether it is C8 (64 KB) or CB (128 KB); that decides where the calibration flash page goes. |
| Oscillators | Two: OSC1 on TIM1, OSC2 on TIM4 | Both timers count at 72 MHz. TIM4 can be hard-synced to TIM1 internally (ITR0, slave reset mode). |
| Charge DAC | MCP4728: channel A = OSC1, B = OSC2, C/D spare | On hand, and also used by C&P. 12-bit: the bottom octaves get few DAC steps (see risks). |
| CV front-end | MCP6004 on a filtered 3.3 V analog rail | Rail-to-rail, so the ADC is never overdriven. Same part as C&P. |
| Output stages | TL074 on ±12 V | Needed to reach ±5 V. On hand. |
| Ramp core and all ±12 V signals | TL074 on ±12 V | Inverter → integrator (2N3904 reset) → output stage. MCP6004 (3.3 V) only for circuits feeding the ADC. See `hardware/phase3_ramp_core.md`. |

### Eurorack conventions to target

| Signal | Value |
|---|---|
| Power | ±12 V (don't rely on +5 V) |
| Audio outputs | 10 Vpp (±5 V), through about 1 kΩ |
| Pitch | 1 V/oct |
| Modulation CV | ±5 V (LFOs), 0..8 V (envelopes) |
| Gates/sync | 0/+5 V; treat above ~1.5–2.5 V as high |
| Input impedance | 100 kΩ |
| Protection | Every input must survive ±12 V |

### Pitch input: how others do it

**Castor & Pollux** (`hardware/mainboard/analogins.kicad_sch`, `firmware/src/gem_oscillator.c`):
- An MCP6004 inverting stage on a separate +3.3VA rail.
- 100 kΩ input resistors with 162 kΩ / 196 kΩ and 48.7 kΩ / 61.9 kΩ networks.
- A 2.2 nF capacitor gives a low-pass corner around 1.1–1.5 kHz.
- A TVS/ESD diode on each jack.
- Nominal ranges are **0..5 V and 0..6 V** (the user guide gives 0..6 V for pitch). The ADC reading
  is inverted, about 3.2 V down to 0.05 V.
- Firmware: the 12-bit SAMD21 ADC with gain/offset error correction calibrated at the factory,
  cv_min/cv_max settings, a knob range of ±1 octave (configurable), and "0 V means unpatched"
  detection.

**Mutable Instruments** (`plaits/settings.cc`, `plaits/ui.cc`, `braids/settings.h`, `elements/cv_scaler.cc`):
- Also an inverting front-end: every V/OCT scale factor is negative.
- **Two-point calibration**: Plaits uses 1 V and 3 V, Braids uses C2/C4. It is checked against a
  plausibility window and stored in flash.
- Plaits reads a 16-bit SDADC over a span of about 10 V (roughly −3..+7 V, from its default
  calibration constants).
- **Pitch smoothing**: Plaits applies a one-pole filter to the note, and Elements jumps straight to
  the new pitch when the change is more than a quarter-tone.

**Our choice:**
- An inverting MCP6004 stage, like both.
- **−1 V..+7 V (8 octaves)**, mapped to about 3.25..0.05 V (gain −0.4, offset from a VDDA-derived
  reference). That is about 2.3 cents per raw ADC step, and well under 1 cent after 8× oversampling.
  C&P picks a narrower range to suit its 12-bit ADC, while Mutable can cover 10 V because its ADC
  is 16-bit. Ours sits in between.
- Two-point calibration (1 V and 3 V) stored in flash.
- Adaptive smoothing: jump above 50 cents, otherwise a one-pole filter.
- A ~1 kHz RC in the feedback path and a TVS diode on the jack, like C&P.

### Pin map (`vco/inc/config.h`)

| Function | Pins |
|---|---|
| OSC1 (TIM1) | PA8 CH1 reset, PB15 CH3N pulse, PA11 CH4 sub (PA10 is USART1 RX) |
| OSC2 (TIM4) | PB6 CH1 reset, PB7 CH2 pulse, PB8 CH3 sub |
| ADC1, always | PA0 CV1, PA1 CV2, PA6 PW CV1, PA7 PW CV2, PB0 saw1 feedback, PB1 saw2 feedback |
| ADC1, module (firmware D, E) | PA2 all knobs through the 74HC4051, PA3 FM 1, PA4 FM 2, PA5 spare |
| ADC1, first breadboard steps (A, B, C) | PA2 tune1, PA3 tune2, PA4 PW knob1, PA5 PW knob2 |
| Knob multiplexer (74HC4051) | PB3 S0, PB4 S1, PB5 S2; channels 7..0 = TUNE 1, FINE 1, FINE 2, TUNE 2, PW 1, FM 1, FM 2, PW 2 |
| I2C2 (MCP4728) | PB10 SCL, PB11 SDA, PB12 LDAC |
| Debug / menu | PA9 USART1 TX, PA10 USART1 RX, 115200 8N1 |
| External sync in | PA15 (TIM2 CH1, remapped), falling edge |
| Sync switch | PB13 to GND (internal pull-up): on = OSC2 synced to OSC1 |
| LED | PC13 |
| SWD | PA13, PA14 (JTAG pins PA15/PB3/PB4 freed) |

TIM1 uses CH1/CH3N/CH4 (not CH2, and CH3N on PB15 instead of CH3 on PA10) so that PA9/PA10 stay free for the UART. The
48-pin package has only 10 ADC channels, so the eight knobs share one through a 74HC4051.

## Key numbers

- **Timer resolution:** a 1-count error equals 1731/N cents, where N = 72 MHz / f. The prescaler is
  the smallest that keeps ARR within 16 bits. Measured on the host, the worst error is **0.23 cents**,
  at 19.5 kHz, caused by the whole-count period.
- **Pitch math:** a 257-entry Q31 table of 2^-x with linear interpolation. Worst interpolation error
  is 0.0016 cents. No floating point or `pow()` at runtime.
- **Control loop:** TIM3 triggers an ADC scan of 10 channels at 16 kHz (each scan takes 34 µs).
  Averaging 8 scans gives a **2 kHz** update rate.
- **Glitch-free updates:** PSC, ARR and the CCRs are preloaded, and UDIS is held while they are
  written, so every change lands at a period boundary.
- **MCP4728:** a 4-channel fast write takes about 200 µs at 400 kHz. LDAC latches all channels
  together.

## Risks and open points

1. **Ramp amplitude in the bottom octaves.** The charge code is proportional to f, so over 8 octaves
   the bottom octave gets only about 16 codes. Mitigations, in order: per-octave calibration
   (Phase 4), switching the integrator R for low ranges, or a 16-bit DAC.
2. **VDDA is the ADC reference.** The 48-pin F103 has no separate VREF+ pin, so tuning drifts with
   the Blue Pill's regulator. Feed VDDA from a clean supply, or add VREFINT (ADC channel 17) for a
   ratiometric correction. Build the front-end offset from VDDA so that part of the drift cancels.
3. **MCP4728 at 5 V needs 3.5 V logic highs.** Pull SDA/SCL up to 5 V; PB10/PB11 are 5 V tolerant.
   If it runs at 3.3 V, keep gain ×1 (0..2.048 V).
4. **Shared LDAC.** Both charge voltages change at the control tick, not at each oscillator's own
   reset. The cost is an amplitude error lasting at most one period after a pitch change.
5. **F1 I2C errata** (BUSY flag stuck). There is a recovery routine, untested on hardware.

## Phases

### Phase 0: Foundation ✅ (done, checked on hardware)
- [x] Standalone Makefile: C compiled as C, incremental builds, `make test`, `make flash`.
- [x] Modules:
  - `pitch` (pure math, host-testable)
  - `dco_math` (pure math, host-testable)
  - `dco` (timers)
  - `cv` (ADC + DMA)
  - `i2c` (with bus recovery)
  - `mcp4728`
  - `debug` (UART)
  - `board`
- [x] ADC calibration at boot; full 12-bit range; 8× oversampling.
- [x] `dco_t` driver for TIM1 and TIM4: per-octave prescaler, preloaded CCRs, reset/pulse/sub outputs.
- [x] Pitch lookup table, two-point calibration math, adaptive smoothing.
- [x] Host tests (`make test`).
- [x] **On hardware:**
  - Flash it and check the UART status line.
  - Use the scope to check PA8/PA10/PA11 and PB6/PB7/PB8 while sweeping a pot on PA0.
  - Measure the time spent in the control interrupt (it is printed): 11–12 µs.
  - Result: tracks C2–C10, prescaler switches cleanly. The slow phase drift between the two
    oscillators came from CV noise, and went away with the stronger smoothing below.
- *Done when:* both oscillators follow PA0 and show no runt pulses on the scope while sweeping.

### Phase 1: Accurate digital pitch 🟡 (in progress)
- [x] Median-of-3 spike rejection plus a ~20 Hz one-pole filter (`PITCH_SMOOTH_SHIFT 4`).
  Measured on the breadboard: ADC noise is ~65 raw16 counts p-p (~4 LSB after 8× averaging);
  the pitch now holds within ~1.5 cents (was ~6). A 100 nF cap on PA0 only cut it ~13%, so the
  noise is mostly VDDA/internal: give VDDA its own filtering on the PCB.
- [x] `pp` (raw CV spread per 200 ms window) on the status line.
- [x] Tune knobs on (`HW_HAS_TUNE_KNOBS`, PA2/PA3, +-2 octaves). Checked on hardware.
- [x] CV2 input (`HW_HAS_PITCH2_CV`, firmware C). Checked on hardware through the MCP6004 stage:
  both inputs track within ~0.02 octave at 0–3 V. Precise calibration waits for the PCB.
- [x] Calibration over the UART (`c`): 1 V / 3 V readings, plausibility check (+-25 % of the
  expected span, sign must match the front-end), stored at 0x0800FC00 with magic, version and
  CRC-32. Stored values that no longer fit the front-end in config.h are ignored at boot.
  Checked on hardware: breadboard ADC was ~-150 raw16 offset, +0.45 % gain; after calibration
  0.413 V -> 1.238 V at PA0 gives 1.996 octaves (multimeter-limited). Reload after reset and
  rejection of a bad span both work.
- [ ] Optionally, VREFINT correction (would show whether the leftover noise is VDDA).
- *Done when:* with a bench supply, the scope or a tuner shows ±1–2 cents across 8 octaves.

### Phase 2: Timer outputs complete ✅ (checked on hardware)
- [x] PW knobs (PA4/PA5, 50–95 %) plus PW CV (PA6/PA7, 10 %/V, sum limited to 5–95 %).
- [x] Hard sync of OSC2 to OSC1 (`s` key): TIM4 slave reset from ITR0. TIM1's trigger output is
  OC1REF (the reset pulse), not the update event, which `dco_apply()` masks while writing.
- [x] External sync of OSC1 (`x` key): falling edge on PA15 → TIM2 capture → TIM1 ITR1. If OSC2
  is synced to OSC1 it follows too.
- [x] External sync input circuit (switches at about 2 V, protects PA15 from ±12 V):
  jack → 100k → base of a 2N3904; 47k and a 1N4148 (cathode to base) from base to GND;
  emitter to GND; collector to PA15 with 10k to 3.3 V.
- [x] Sync switch on PB13 (OSC2 to OSC1), debounced.
- [x] Build variants for what is wired up: `make FW=A|B|C|D|E` (see README).
- *Done when:* the scope shows all outputs locked together, with no glitches under PWM and sync.

### Phase 3: Ramp core on a breadboard
Circuit, parts, expected numbers and bring-up steps: [`hardware/phase3_ramp_core.md`](hardware/phase3_ramp_core.md).
- Integrator, plus a reset switch (2N3904, or a DG4xx-type analog switch) driven by the reset output.
- Feed the charge voltage from a pot first, then from the MCP4728 (`make FW=B` or `FW=C`).
- *Done when:* the saw stays clean, and its amplitude stays within about ±5% over the range.

### Phase 4: Amplitude tracking and calibration 🟡 (firmware written, not tested on hardware)
- [x] `a` key: for each oscillator, plays C2..C10, measures the ramp height on PB0/PB1 and searches
  the DAC code that gives 5.0 V. Nine codes per oscillator are stored in flash and interpolated
  against the nominal code, which is exact for any scale + offset error (`ramp.c`).
- [x] Height = the highest of many ADC samples (they are not synchronous with the ramp), so the
  slow reset edge of the MCP6004 buffer does not matter. The buffer clips at 5.5 V of ramp.
- [x] Below DAC code 128 the output alternates between two codes at 2 kHz, for 1/16 step
  resolution without the optional fine DAC channels (one step is 7 % of the height at C2).
- [x] The DAC is also updated while a status line is being printed (it used to pause for ~20 ms).
- [x] Host tests with a simulated ramp core (parts ±12 %, offset ±9 mV, noise, clipping, slow
  buffer): within 1 % from C2 to C10; without calibration up to 86 % too tall at C2.
- [ ] Check on hardware: needs steps 8 to 12 of the breadboard guide.
- [ ] Glides: the DAC changes at 2 kHz, the timers at the next period start. Check on the scope for
  bumps in the height.
- *Done when:* the amplitude is flat across octaves after calibration, and glides cause no bumps.

### Phase 5: Eurorack I/O, module design 🟡 (schematic and firmware written, not tested on hardware)
- [x] Panel: 12 HP, layout B of `hardware/panel/paper_panel.pdf`. Eight knobs (TUNE, FINE, PW, FM for each
  oscillator), 14 jacks, sync switch, LED.
- [x] Knobs through a 74HC4051. Each is read at 125 Hz, on the second frame after switching, so that the
  charge from the previous knob has gone (simulated: 0.2 cents from a neighbour turned end to end).
- [x] FINE: +-2 semitones.
- [x] FM 1 and FM 2 (follows FM 1 when unplugged): exponential, 0..1 octave per volt, squared knob curve,
  added after the pitch smoothing. The control loop runs at 2 kHz: right for vibrato, envelopes and slow
  modulation, not for clean audio-rate FM.
- [x] `z` key stores the FM zero: 1 % off in the reference would detune by 60 cents at full FM.
- [x] MIX = -0.47 x (SAW 1 + SAW 2), on the spare part of U701.
- [x] 3.3 V from an LP5907MFX-3.3 (on hand) behind the 7805: much less noise on the ADC reference than an
  AMS1117. It allows 5.5 V in and 1 to 10 uF in total on its output; the schematic has 9.7 uF.
- [x] Footprints assigned and checked against the symbols; parts list in `hardware/PARTS.md`.
- [ ] Check on hardware: steps 13 to 15 of the breadboard guide.
- [x] PCB layout: 2 layers, one 60.4 x 99.5 mm board, all parts soldered by hand (0805, SOIC), JLCPCB limits.
  Pictures in `hardware/board.pdf`. Made by `hardware/scripts/build_pcb.py`; the result is kept in `hardware/vco/layout.json`
  and redrawn with `STAGE=draw`. KiCad's check is clean and `check_pcb.py` looks at the analog side.
- [ ] Check the SYNC toggle in hand against its footprint (three pins 2.54 mm apart).
- [ ] Order the PCB: only after steps 7 to 15 pass.
- Power: ±12 V in, a reverse-protection diode, 5 V and a clean 3.3 VA rail.
- Pitch and PW inputs (the circuit above), with protection on every jack.
- Outputs at 10 Vpp through 1 kΩ.
- Optionally, unpatched-jack detection (C&P uses 0 V detection; Mutable uses a normalization probe).
- *Done when:* it tracks a sequencer or MIDI-CV to within a few cents over 5+ octaves.

### Phase 6: Extras, then the PCB
- Glide, and an LFO or detune between the oscillators.
- PCB and panel.
