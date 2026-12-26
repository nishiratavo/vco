# vco
Eurorack dual VCO based on the Juno-106 DCO design, with an STM32F103 (Blue Pill).

Inspired by Thea Flowers' [The design of the Juno DCO](https://blog.thea.codes/the-design-of-the-juno-dco/)
and her [Castor & Pollux](https://github.com/wntrblm/Castor_and_Pollux). See [PLAN.md](PLAN.md) for the
design and roadmap.

## Building

The toolchain is expected in `tools/` at the root of the repo (the Arm GNU toolchain, as described in the
STM32-base [setup guide](https://stm32-base.org/guides/setup)). The startup and linker files come from
[STM32-base](https://github.com/STM32-base/STM32-base) and the HAL from
[STM32-base-STM32Cube](https://github.com/STM32-base/STM32-base-STM32Cube).

```sh
cd vco
make          # firmware A -> build/A/vco.elf, build/A/vco.bin
make test     # host unit tests (needs gcc)
make flash    # flash with st-flash (ST-Link)
make all-fw   # build and test every variant
```

Add `FW=` to pick what is wired up; the letters are the ones in
[`hardware/breadboard_tests.pdf`](hardware/breadboard_tests.pdf):

| Option | Hardware |
|---|---|
| `FW=A` (default) | Pots straight on the ADC pins, no DAC |
| `FW=B` | A + MCP4728 DAC |
| `FW=C` | B + MCP6004 input stages |
| `FW=D` | B with the knobs through a 74HC4051, plus FINE knobs and FM inputs |
| `FW=E` | C with the same: the finished module |
| `FW=C RF=33` | C (or E) with 33k instead of 39k in the pitch inputs |

For example `make flash FW=C RF=33`. The boot message shows the variant. Recalibrate (`c`) after moving
between A, B or D and C or E.

Serial port: 115200 8N1, PA9 = TX (to the adapter's RX), PA10 = RX (to the adapter's TX),
e.g. `picocom -b 115200 /dev/ttyUSB0`. Keys:

| Key | Action |
|---|---|
| `c` | Calibrate the pitch input: apply 1 V, Enter, apply 3 V, Enter. Saved to flash. |
| `i` | Show the calibration in use |
| `a` | Calibrate the ramp heights: plays C2 to C10 on both oscillators, about 15 s, saved to flash. Needs the DAC and the saw feedback (PB0, PB1). |
| `r` | Show the measured ramp heights in the status line on / off |
| `k` | Show the knobs (%) and the FM input voltages instead of the status line on / off. Firmware D, E. |
| `z` | Store the FM zero: unplug FM 1 and FM 2, Enter. Saved to flash. Firmware D, E. |
| `d` | Erase the stored calibrations (pitch, ramp and FM zero), go back to the defaults |
| `s` | Hard sync OSC2 to OSC1 on / off (after a reset it follows the sync switch) |
| `x` | External sync of OSC1 from PA15 on / off (off after a reset) |
| `p` | Pause / resume the status line |
| `h` | Help |

The sync switch (PB13 to GND) also turns the OSC2 sync on and off. The last one used, switch or `s`, wins.
