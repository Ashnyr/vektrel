use embassy_time::Instant;
use vektrel_diagnostics::{Counter, TimeStats};

/// Number of successfully decoded messages.
pub static DECODED_COUNT: Counter = Counter::new();

/// Number of messages dropped by [`link::try_send`].
pub static DROPPED_MESSAGES: Counter = Counter::new();

/// Number of times block preparation was not ready when requested by the ISR.
pub static UNDERRUN_COUNT: Counter = Counter::new();

/// Execution-time statistics for motion target planning.
pub static PLAN_TARGET: TimeStats<Instant> = TimeStats::new();
