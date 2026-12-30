# <img src="../docs/assets/icons/move-3d.svg" width="24" height="24" style="vertical-align: middle;"> Vektrel Motion

A `no_std` motion-planning and step-execution library, with no dependency
on any specific hardware. It's the part of Vektrel that answers "given a
target position and a feedrate, how fast can the machine safely move, and
exactly when should each step happen" — see
[`docs/motion.md`](../docs/motion.md) for the full derivation of how it
gets there (junction deviation, look-ahead, Austin's stepper acceleration
recurrence, and the numerical edge cases that came out of running this on
real hardware).

Used by [`vektrel-firmware`](../vektrel-firmware); see
[`docs/architecture.md`](../docs/architecture.md) for how a block moves
through this library as part of the system as a whole.

## Layout

| Module | Responsibility |
|---|---|
| `planner` | Converts target positions into speed-constrained blocks (`MotionPlanner`) |
| `executor` | Turns a planned block into step timing (`MotionExecutor`) |
| `block` | `Block` / `BlockExecution`; the data the two halves above hand off through |
| `buffer` | Fixed-capacity `RingBuffer`, no allocation |
| `config` | `MotionConfig`, `BacklashConfig`; machine calibration |
| `geometry` | `Axis`, `AxisSign`, `Boundary` |

## The `estimator` binary

The `estimator` binary lets the host preview a job's timing and geometry without
touching the firmware. It runs the same planner and step-timing logic offline,
against a given `MotionConfig` and G-code, to estimate motion duration before
the job is streamed to the machine.

### Output

The binary writes a single comma-separated record to `stdout`, with fields
ordered as follows:

| Position | Field | Type |
| ---: | --- | --- |
| 1 | line_count | `u32` |
| 2 | duration_secs | `f32` |
| 3 | min_x | `f32` |
| 4 | min_y | `f32` |
| 5 | max_x | `f32` |
| 6 | max_y | `f32` |

The bounding box includes drawing movements only, excluding repositioning
moves performed with the tool up. Empty bounds are represented by four
empty fields.

For example:

```text
428,18.42,12.5,8.0,187.5,92.0
```

Diagnostic messages and errors are written to `stderr`, keeping `stdout`
machine-readable.

### Build

The estimator is a separate binary (not the library itself) because it needs
an environment `no_std` does not provide, such as file I/O. Build it with:

```bash
cargo build --release --bin estimator --features bin
```
