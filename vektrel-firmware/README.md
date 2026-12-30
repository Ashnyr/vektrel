# <img src="../docs/assets/icons/cpu.svg" width="24" height="24" style="vertical-align: middle;"> Vektrel Firmware

The ESP32 application that drives Vektrel's stepper motors and tool servo,
and transmits the host's binary protocol over UART. It owns real hardware
(step/dir pins, limit switches, a servo, a timer interrupt) and executes
motion planned by [`vektrel-motion`](../vektrel-motion). For how it's
organized internally, see [`docs/firmware.md`](../docs/firmware.md); for the
wire protocol, see [`docs/protocol.md`](../docs/protocol.md).

Built on [`esp_hal`](https://github.com/esp-rs/esp-hal) and
[Embassy](https://embassy.dev/), targeting the original ESP32 (Xtensa,
dual-core hardware,  not the S2/S3/C3/C6 variants).

## Requirements

- Rust. [Installation Guide](https://rust-lang.org/tools/install/)
- The `ESP` Rust toolchain (Xtensa target support)
- `espflash`

## Setup

Install the `ESP` Rust toolchain with:

```bash
cargo install espup
espup install
```

Install `espflash` with:

```bash
cargo install espflash
# or
cargo binstall espflash
```

## Build and flash

```bash
cargo run --release
```

This builds the firmware and flashes it to the connected ESP32.
