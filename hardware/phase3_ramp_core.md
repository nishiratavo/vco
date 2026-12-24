# Phase 3: ramp core (breadboard, one oscillator)

One oscillator first (OSC1). OSC2 is the same circuit on a second TL074,
driven by DAC B and PB6.

**Schematic:** the breadboard schematic that matches the part numbers on this
page is in git history (commit 7a4f4dc, `hardware/vco/vco.pdf`; get it with
`git show 7a4f4dc:hardware/vco/vco.pdf > ramp_core.pdf`). OSC2 uses R11–R20,
C4–C6, Q2, U2 and J2 for the same positions. The same circuit in the full
module is the OSC1 sheet of [`vco/vco.kicad_pro`](vco/vco.kicad_pro)
(different reference numbers, 5xx).

Op-amp split (project rule):
- **TL074 on ±12 V**: everything that sees Eurorack voltages (this circuit).
- **MCP6004 on 3.3 V**: only for circuits feeding the STM32 ADC.

## How it works

```
 MCU timer ──► DAC A ──► U1A inverter ──► U1B integrator ──► U1C output ──► SAW OUT
 (period)    0..2.048 V    0..-4.1 V        0..+5.2 V ramp     +5..-5 V
                                               ▲
 PA8 reset pulse (1.5 µs) ──► Q1 shorts C1 ────┘ at the start of every period
```

- The integrator ramps at a slope proportional to the charge voltage `Vc`.
- The firmware sets `Vc` proportional to frequency (`charge_code` in `main.c`).
  Higher notes reset sooner but ramp faster, so the amplitude stays constant.
- **Why the inverter:** with a *negative* `Vc` the integrator ramps *up*.
  The reset transistor's emitter then sits at the integrator's virtual ground (0 V),
  so a plain 3.3 V MCU pin can switch it. With a positive `Vc` the ramp goes
  negative, and the base would need a negative drive.

## Schematic

### U1A: inverter, gain −2

```
                       R10 20k
                   +----/\/\/----+
                   |             |
 VOUTA --R1 10k----+             |
                   |    U1A      |
                   +---|- \      |
                       |   >-----+-------- Vc  (0 .. -4.10 V)
               GND ----|+ /
```

Optional for later (Phase 4): DAC C through `R2 160k` into the same `-`
node gives a 16× finer "low range" input for the bottom octaves. Leave it
out for now.

### U1B: integrator with reset

```
                           C1 2.2 nF  (C0G/NP0 ceramic or film, NOT X7R)
                    +----------||----------+
                    |                      |
                    |   Q1 2N3904          |
                    +---E            C-----+
                    |        B             |
 Vc ----R3 18k------+        |             |
                    |        |             |
                    +---|- \ |             |
                        |   >+-------------+------ RAMP  (0 .. +5.2 V)
               GND -----|+ / |   U1B
                             |
 PA8 ----R4 1k---------------+ (to Q1 base)
                             |
                           R5 10k
                             |
                            GND
```

Careful, the drawing is cramped:
- **Q1 emitter** goes to the U1B `-` input (pin 6).
- **Q1 collector** goes to the U1B output (pin 7).
- **Q1 base** goes to R4 (from PA8) and R5 (to GND).
- C1 sits between pin 6 and pin 7, in parallel with Q1.

### U1C: output, ±5 V saw

```
                      R7 20k
                 +----/\/\/----+
                 |             |
 RAMP ---R6 10k--+             |
                 |             |
 -12V ---R8 47k--+---|- \      |
                     |   >-----+---R9 1k---- SAW OUT
             GND ----|+ /   U1C
```

`Vout = -2 * RAMP + 12 V * 20k/47k ≈ 5.1 V - 2 * RAMP`, so the output falls
from about +5 V to about −5 V (a falling saw, 10 Vpp). R9 is the usual
Eurorack 1 kΩ output resistor. Choosing rising or falling can wait until
Phase 5.

### U1D: unused

Tie U1D `+` (pin 12) to GND and `-` (pin 13) to its output (pin 14).

## Parts

| Ref | Value | Notes |
|---|---|---|
| U1 | TL074 | ±12 V |
| Q1 | 2N3904 | BC547 / 2N2222 also fine |
| C1 | 2.2 nF | **C0G/NP0 or polypropylene/polystyrene film**. X7R changes value with voltage, which bends the ramp. |
| R1, R6 | 10k | 1 % metal film if you have them |
| R10, R7 | 20k | (or 2 × 10k in series) |
| R3 | 18k | sets the amplitude; 15k–22k are all fine, the firmware calibrates it later |
| R4 | 1k | base drive, ~2.6 mA from PA8 |
| R5 | 10k | keeps Q1 off when PA8 is low or unpowered |
| R8 | 47k | output offset (use ~36k if you run on ±9 V) |
| R9 | 1k | output protection |
| — | 100 nF ×2 | at U1 pin 4 and pin 11, to GND, as close to the chip as possible |
| — | 10 µF ×2 | +12 V and −12 V rails on the breadboard |

TL074 pinout (DIP-14, notch up, pin 1 top-left):
`1 OUT A, 2 −A, 3 +A, 4 V+ (+12), 5 +B, 6 −B, 7 OUT B, 8 OUT C, 9 −C, 10 +C, 11 V− (−12), 12 +D, 13 −D, 14 OUT D`.

2N3904 (TO-92, flat face toward you, legs down): **E B C**.

## MCP4728 wiring

| MCP4728 | Blue Pill |
|---|---|
| VDD | 3.3 V |
| VSS | GND |
| SCL | PB10 |
| SDA | PB11 |
| LDAC | PB12 |
| RDY | not connected |
| VOUTA | R1 (OSC1) |
| VOUTB | OSC2 later |

I2C needs pull-ups: 4.7k from SCL and from SDA to 3.3 V, unless the breakout
board already has them (most do; look for two resistors near the header).
With VDD = 3.3 V the firmware uses the internal 2.048 V reference, gain ×1
(`MCP4728_GAIN_X2 0`), so VOUTA spans 0..2.048 V.

## Power and safety

- **Common ground:** the ±12 V supply GND, the Blue Pill GND and the scope
  ground must all be connected.
- The only link from the ±12 V side to the MCU is PA8 → R4 → Q1 base. That
  node never goes above ~0.75 V, so the MCU pin is safe.
- **Don't** connect RAMP or SAW OUT to any Blue Pill pin. Feeding the ramp back
  to the ADC comes in Phase 4, through a divider and an MCP6004 buffer.
- Bring up ±12 V with the TL074 in place but before connecting PA8. Check
  that RAMP isn't stuck at a rail, then connect the reset.

## Expected numbers (R3 = 18k, C1 = 2.2 nF, firmware as of Phase 1)

The firmware sets DAC code 4095 at the top of the range (19.9 kHz), so the
amplitude is `2 × 2.048 V / (19.9 kHz × 18k × 2.2 nF) ≈ 5.2 V` at every pitch.

| Octave (`oct`) | f | DAC code | VOUTA | Vc |
|---|---|---|---|---|
| 2 | 65 Hz | 13 | 6.5 mV | −13 mV |
| 4 | 262 Hz | 54 | 27 mV | −54 mV |
| 6 | 1047 Hz | 215 | 108 mV | −215 mV |
| 8 | 4186 Hz | 861 | 431 mV | −861 mV |
| 10 | 16.7 kHz | 3444 | 1.72 V | −3.44 V |

**Known limit (fixed in Phase 4):** TL074 input offset (3 mV typical,
10 mV max), times the inverter's noise gain of 3, adds roughly ±9 mV to Vc.
- At octave 8 and up that is under 1 % of amplitude.
- At octave 5 it is about 8 %; at octave 2, the bottom, it can be over 50 %.
- So expect the ramp to be too big or too small in the low octaves. Phase 4
  measures the real amplitude per octave and corrects the DAC codes. The
  optional DAC C fine channel fixes the code resolution down there (13 codes
  at C2).

**ngspice check** (generic 3 MHz, 13 V/µs op-amp model, not a TL074 vendor model):
- Peak 5.0–5.2 V from C2 to C10 with no op-amp offset; straight to within 2 mV.
- The ramp discharges in about 0.5 µs, well inside the 1.5 µs reset pulse.
- With 3 mV of offset in both op-amps, the error is ±0.6 % at octave 8, ±6 % at
  octave 5 and ±46 % at octave 2.
- RAMP dips to about −0.26 V at each reset, so the Phase 4 ADC buffer must
  tolerate a small negative input.

## Bring-up steps

1. **DAC.** Set `HW_HAS_MCP4728 1` in `vco/inc/config.h`, then flash.
   - The boot message must *not* say "MCP4728 not responding".
   - The status line must show `i2c err 0`.
   - Measure VOUTA with a meter: it should match the table above, and double
     when you go up one octave.
2. **Inverter.** U1A pin 1 should read −2 × VOUTA.
3. **Integrator.** Power up first with PA8 not connected: RAMP will drift to
   the + rail (no reset), which is normal. Then connect PA8 → R4.
   - Scope CH1 on PA8 (trigger), CH2 on RAMP (pin 7).
   - Expect a ramp from ~0 V up to ~5 V, snapping to 0 at every reset pulse,
     with a short flat bottom (~1.5 µs).
4. **Amplitude survey.** Note the ramp peak voltage at `oct` ≈ 4, 5, 6, 7, 8,
   9, 10. That table is the input for Phase 4.
5. **Output.** SAW OUT should be the same ramp, inverted, centred on 0 V,
   about 10 Vpp.

What to look for on the scope:
- **Ramp bottom:** should be close to 0 V (Q1 saturates at a few tens of mV).
- **Reset width:** the flat part should match `RAMP_RESET_NS`. If the ramp
  doesn't fully discharge at the top octave, lower R4 to 680 Ω.
- **Curvature:** the ramp should be straight. If it bends, C1 is probably
  X7R, or the TL074 is near a rail.
- **Steps during a slow pot sweep:** each DAC update changes the slope. Small
  bumps in the peak are expected at 2 kHz updates (Phase 4 topic).
