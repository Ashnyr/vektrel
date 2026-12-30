<a name="readme-top"></a>

<p align="center">
  <img src="./docs/assets/banner.svg" width="auto" height=400 alt="Vektrel banner animation" />
</p>

# Vektrel

<div align="center">

**From G-code to physical motion, built end to end.**

Vektrel turns G-code into coordinated motion on a physical two-axis pen
plotter. A host application parses the job and streams it over a custom binary
protocol to an ESP32. The firmware executes it in real time, using a standalone
`no_std` Rust library that plans the motion and generates the step timing.

</div>

## <img src="./docs/assets/icons/list-tree.svg" width="24" height="24" style="vertical-align: middle;"> Contents

- [Overview](#-overview)
  - [Demo](#demo)
  - [What is Vektrel?](#what-is-vektrel)
  - [Why?](#why)
- [Architecture](#-architecture)
  - [Firmware](#firmware)
  - [Host](#host)
  - [Motion](#motion)
- [Features](#-features)
  - [Design highlights](#design-highlights)
- [Repository structure](#-repository-structure)
- [Setup](#-setup)
- [Further reading](#-further-reading)
- [License](#-license)

## <img src="./docs/assets/icons/compass.svg" width="24" height="24" style="vertical-align: middle;"> Overview

### Demo

https://github.com/user-attachments/assets/d8569d83-d554-4cd4-81b4-a376247b00c8

<br>

<p align="center">
  <img src="./docs/assets/gallery/vekint.png" alt="The Vektrel terminal interface, shown in VS Code and Zed" width="580px">
  <br>
  <sub>The terminal interface, in VS Code (left) and Zed (right).</sub>
</p>

<br>

| <img src="./docs/assets/gallery/bird-low.png" alt="Drawing produced by the plotter, bird" height="480" > | <img src="./docs/assets/gallery/moon-byrd-low.png" alt="Drawing produced by the plotter, Moon Byrd" height="480"> |
|:---:|:---:|

<br>

### What is Vektrel?

Vektrel is a motion-control system for a two-axis CNC pen plotter. An ESP32
drives two stepper axes and a servo-controlled pen, and takes its commands from
a desktop application over UART. The input is G-code, or SVG converted to
G-code.

The project is split into three parts:

- **`vektrel-motion`** is a `no_std` motion-planning and step-execution
  library with no hardware dependencies, so it can be reused with a different
  firmware.
- **`vektrel-firmware`** is the ESP32 application. It connects
  `vektrel-motion` to the real peripherals (steppers, limit switches, a servo,
  UART) and speaks the wire protocol.
- **`vektrel-host`** is a desktop application that parses G-code, manages the
  streaming protocol, and provides the user interface.

<p align="center">
    <img src="./docs/assets/diagram-01.svg" alt="Overview diagram" width="90%">
</p>

### Why?

Vektrel started as a way to learn how motion control works below the level of
existing CNC firmware. Instead of building on GRBL or another established
controller, I implemented the underlying pieces myself to understand how they
fit together: motion planning, junction speed limits, acceleration profiles,
Bresenham stepping, timer-driven execution, and communication with a host.

Building it on a real machine shaped much of the design. Sign conventions that
silently collapse junction speeds to zero, and floating-point edge cases that
produce plausible numbers and strange motion, only showed up once motors were
attached. Drawing a curve as a curve ended up touching every layer, from the
protocol down to the mechanics.

## <img src="./docs/assets/icons/drafting-compass.svg" width="24" height="24" style="vertical-align: middle;"> Architecture

### Firmware

`vektrel-firmware` runs on an ESP32 (Xtensa, one core in use) with `esp-hal`
and Embassy. It owns the hardware: the stepper step and direction pins, the
limit switches, the pen servo, and the UART link to the host.

Work is split across a handful of Embassy tasks, each with a narrow
responsibility: receiving and parsing protocol frames, sending acks, events and
logs, running barrier operations (tool moves, dwells, homing) without blocking
the rest of the system, and preparing motion blocks ahead of the timer
interrupt that executes them. The ISR stays thin: it pops a block that is
already prepared, commits it, and steps the motors.

### Host

`vektrel-host` is a terminal-based (TUI) desktop application, written in
Python around an async, Elm-style update loop. It converts input geometry
(G-code, or SVG via `vpype`) into a stream of motion commands, and manages a
credit-based flow-control protocol over serial: the firmware advertises how
many blocks its buffer can hold, and the host only sends as many commands as it
has credit for, reclaiming a credit each time the firmware reports a segment
finished. This keeps the firmware's buffer full without ever overrunning it.

### Motion

`vektrel-motion` is the part of the project with no hardware dependencies at
all. It is a `no_std` library covering everything from "here is a target
position and a feedrate" to "here is the delay before the next step pulse."

It is split into a planner and an executor. The planner (`MotionPlanner`) turns
queued target positions into speed-constrained blocks: it works out how fast
the machine can safely enter and exit each corner (junction deviation), and
propagates those constraints backward and forward across the queue so a block
is never asked to decelerate faster than physics allows. The executor
(`MotionExecutor`) turns those blocks into step timing, using Bresenham
interpolation between the two axes, Austin's stepper acceleration recurrence,
and, optionally, backlash compensation on direction changes. Everything that
runs inside the timer interrupt is limited to integer stepping and fixed-point
timing.

See [`architecture.md`](./docs/architecture.md) for more details.

## <img src="./docs/assets/icons/layers.svg" width="24" height="24" style="vertical-align: middle;"> Features

- **Look-ahead motion planning** with junction-deviation cornering and
  backward/forward speed propagation, so the machine does not stop at every
  vertex of a polyline.
- **Trapezoidal and triangular acceleration profiles**, generated step by step
  with Austin's recurrence in fixed-point arithmetic and continuous across
  block boundaries.
- **Interrupt-driven step generation** on a hardware timer, with block
  preparation done ahead of time in an async task instead of inside the ISR.
- **Credit-based flow control** over a framed binary protocol whose parser
  resynchronizes after corrupted or dropped bytes.
- **`no_std` Rust** on the Embassy async executor, with a standalone motion
  library that has no hardware dependencies.
- **Runtime diagnostics**: atomic counters and timing statistics, queried over
  the protocol, for a board with no debugger attached.
- Per-axis backlash compensation on direction reversal.
- G-code input, and SVG through `vpype`.

**Built with** Rust (`no_std`), Embassy, `esp-hal`, ESP32 (Xtensa), Python,
`vpype`, and [Emblize](https://github.com/Ashnyr/Emblize) for binary
serialization.

### Design highlights

- **A predictable real-time path.** Square roots and divisions run in a task
  ahead of time, and the timer interrupt only commits prepared state and steps.
  See [why preparation is a separate stage](./docs/architecture.md#61-why-preparation-is-a-separate-stage).
- **Flow control across the host and firmware boundary.** The host sends only
  as many segments as the firmware has buffer slots for, and gets a credit back
  as each one completes. See [credits](./docs/architecture.md#41-credits).
- **Planning separated from execution.** The planner works in millimeters once
  per segment, and the executor in steps once per tick. See
  [from planned blocks to execution](./docs/motion.md#8-from-planned-blocks-to-execution).
- **Observability without a debugger.** Counters and timing statistics travel
  over the same protocol as the job. See [diagnostics](./docs/firmware.md#diagnostics).

## <img src="./docs/assets/icons/folder-tree.svg" width="24" height="24" style="vertical-align: middle;"> Repository structure

```
vektrel/
├── vektrel-firmware/
│   └── src/
│       ├── bin/        Application entry points
│       ├── protocol/   Host ←→ firmware protocol
│       └── tasks/      Asynchronous firmware tasks
│
├── vektrel-host/
│   └── src/host/
│       ├── gcode/      G-code parsing and processing
│       ├── mcu/        Firmware communication
│       ├── models/     Application state
│       └── widgets/    TUI components
│
├── vektrel-motion/
│   └── src/            Planner, executor, and motion primitives
│
└── docs/               Diagrams, derivations, and other reference material
```

Each crate/package has its own README with details specific to that part
of the system.

## <img src="./docs/assets/icons/square-terminal.svg" width="24" height="24" style="vertical-align: middle;"> Setup

### 1. Firmware

See [`vektrel-firmware/README.md`](./vektrel-firmware/README.md) for toolchain and flashing setup.

### 2. Host

See [`vektrel-host/README.md`](./vektrel-host/README.md) for the Python,
uv, vpype and machine-profile setup.

### 3. Build the estimator

The host requires the estimator binary

```bash
cd vektrel-motion
cargo build --release --bin estimator --features bin
```

## <img src="./docs/assets/icons/book-open.svg" width="24" height="24" style="vertical-align: middle;"> Further reading

Each document below stands on its own, but reading them in this order follows
how a command actually moves through the system: overall shape first, then the
wire between host and firmware, then what the firmware does with what arrives,
then the math underneath that. `future-work.md` sits outside that order.  

- [`architecture.md`](./docs/architecture.md): Every flow end to end, from
  loading a file to a motor stepping, and how buffer depth, streaming, and
  homing fit together.
- [`protocol.md`](./docs/protocol.md): The wire format: frame layout, how
  the parser resynchronizes, and the connection handshake.
- [`firmware.md`](./docs/firmware.md): Why the firmware's tasks are split
  the way they are, what runs inside the timer interrupt and why, and the
  lower-level choices specific to running this on bare-metal ESP32.
- [`motion.md`](./docs/motion.md): The math: junction deviation and
  look-ahead, the derivation of Austin's stepper acceleration recurrence,
  and trapezoidal/triangular motion profiles.
- [`future-work.md`](./docs/future-work.md): Planned changes, such as the
  Rust port of the host and link recovery.

<details>

<summary><kbd>○</kbd></summary>

> Engineering finally fulfilled its purpose.

<p align="center">
  <img src="./docs/assets/gallery/xyz.jpg" width="auto" height=400>
</p>


<blockquote>
  <p align="right"><i>To draw a furry.</i></p>
</blockquote>

<p align="center">
  <sub>
    (The first complete drawing produced while testing the machine)
  </sub>
</p>

</details>

## <img src="./docs/assets/icons/scroll-text.svg" width="24" height="24" style="vertical-align: middle;"> License

MIT License

<div align="right">

[![][back-to-top]](#readme-top)

</div>

[back-to-top]: https://img.shields.io/badge/-BACK_TO_TOP-151515?style=flat-square
