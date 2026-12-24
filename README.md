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
make          # firmware -> build/vco.elf, build/vco.bin
make test     # host unit tests for the pitch math (needs gcc)
make flash    # flash with st-flash (ST-Link)
```

Serial port: 115200 8N1, PA9 = TX (to the adapter's RX), PA10 = RX (to the adapter's TX),
e.g. `picocom -b 115200 /dev/ttyUSB0`. Keys:

| Key | Action |
|---|---|
| `c` | Calibrate the pitch input: apply 1 V, Enter, apply 3 V, Enter. Saved to flash. |
| `i` | Show the calibration in use |
| `d` | Erase the stored calibration, go back to the defaults |
| `s` | Hard sync OSC2 to OSC1 on / off (off after a reset) |
| `x` | External sync of OSC1 from PA15 on / off (off after a reset) |
| `p` | Pause / resume the status line |
| `h` | Help |
