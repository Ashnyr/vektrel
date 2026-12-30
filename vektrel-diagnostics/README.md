# <img src="../docs/assets/icons/gauge.svg" width="24" height="24" style="vertical-align: middle;"> vektrel-diagnostics

Lightweight, `no_std`-compatible counters and timing statistics, usable from
interrupt context without a lock.

Split out of `vektrel-firmware` so the same instrumentation can be reused in
`vektrel-motion`'s host-side tooling (e.g. the estimator binary) — both
depend on this crate instead of firmware code depending on motion code, or
either reimplementing the same atomics twice.

## What's here

- **`Counter`**: An atomic occurrence count. Missed deadlines, dropped
  messages, anything you just need a running total of.
- **`TimeStats<I>`**: min/max/average duration in microseconds for a single
  repeated span of code, via `record`/`record_async`.
- **`IntervalStats<I, N, A>`**: The same idea extended to `N` phases within
  one span, so you can see where inside a function time actually goes
  instead of only how long the whole thing took. `A` selects whether each
  slot tracks a running minimum (`RecordMin`) or maximum (`RecordMax`).

All three are safe to declare as `static` and update from any context,
including a timer ISR — see `TimeStats`' own doc comment for why atomics
with `sum`/`count` are used instead of a running average.

## `TimeInstant`

Every timing type here is generic over a `TimeInstant`, which is what lets
the same code compile against `std::time::Instant` (host) or
`embassy_time::Instant` (firmware) without this crate depending on either by
default. Enable whichever one applies:

```toml
# firmware
vektrel-diagnostics = { ..., features = ["embassy"] }

# simulation / tooling
vektrel-diagnostics = { ..., features = ["std"] }
```

## Usage

```rust
use vektrel_diagnostics::{Counter, TimeStats, IntervalStats, RecordMax};

static UNDERRUN_COUNT: Counter = Counter::new();
static PLAN_TARGET: TimeStats<embassy_time::Instant> = TimeStats::new();
static MESSAGE_TASK_INTERVALS: IntervalStats<embassy_time::Instant, 2, RecordMax> =
    IntervalStats::new();

// Counter
UNDERRUN_COUNT.inc();

// TimeStats
PLAN_TARGET.record(|| {
    // ... work being timed ...
});

// IntervalStats, two phases: serialize, then write
let mut tracker = MESSAGE_TASK_INTERVALS.start();
// ... serialize ...
tracker.measure_next();
// ... write to UART ...
tracker.measure_next();
```

Read back with `.snapshot()` on any of the three; `.reset()` clears a given
stat back to its initial state.