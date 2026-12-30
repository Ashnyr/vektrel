//! Logging macros backed by the protocol log channel.
//!
//! Gated by [`can_send_logs`](crate::protocol::link::can_send_logs): logs are
//! silently skipped when the link isn't connected (outside of `dev-logs`
//! builds). Unlike `send`/`try_send`, a dropped log never counts toward
//! `DROPPED_MESSAGES`, logs are diagnostic only, and losing one has no
//! effect on protocol correctness.
//!
//! The `_nowait` variants do not wait for available channel capacity and may
//! discard messages when the channel is full.

pub mod panic;

#[doc(hidden)]
#[macro_export]
macro_rules! log {
    ($level:ident, $($arg:tt)*) => {{
        use heapless::String;
        use core::fmt::Write;
        use $crate::protocol::{Log, LOG_CH};
        if $crate::protocol::link::can_send_logs() {
            let mut s: String<64> = String::new();
            let _ = write!(s, $($arg)*);
            let msg = Log::$level(s);
            LOG_CH.send(msg).await;
        }
    }};
}

#[doc(hidden)]
#[macro_export]
macro_rules! log_nowait {
    ($level:ident, $($arg:tt)*) => {{
        use heapless::String;
        use core::fmt::Write;
        use $crate::protocol::{Log, LOG_CH};
        if $crate::protocol::link::can_send_logs() {
            let mut s: String<64> = String::new();
            let _ = write!(s, $($arg)*);
            let msg = Log::$level(s);
            let _ = LOG_CH.try_send(msg);
        }
    }};
}

/// Sends an informational log message, waiting if the log channel is full.
///
/// # Panics
/// This macro will panic at runtime if called inside a context that holds exclusive
/// mutable borrow of [`Link`](crate::protocol::link::Link)
#[macro_export]
macro_rules! info {
    ($($arg:tt)*) => {{
        use $crate::log;
        log!(Info, $($arg)*);
    }};
}

/// Sends an informational log message without waiting.
///
/// The message is discarded if the log channel is full.
///
/// # Panics
/// This macro will panic at runtime if called inside a context that holds exclusive
/// mutable borrow of [`Link`](crate::protocol::link::Link)
#[macro_export]
macro_rules! info_nowait {
    ($($arg:tt)*) => {{
        use $crate::log_nowait;
        log_nowait!(Info, $($arg)*);
    }};
}

/// Sends a warning log message, waiting if the log channel is full.
///
/// # Panics
/// This macro will panic at runtime if called inside a context that holds exclusive
/// mutable borrow of [`Link`](crate::protocol::link::Link)
#[macro_export]
macro_rules! warn {
    ($($arg:tt)*) => {{
        use $crate::log;
        log!(Warn, $($arg)*);
    }};
}

/// Sends a warning log message without waiting.
///
/// The message is discarded if the log channel is full.
///
/// # Panics
/// This macro will panic at runtime if called inside a context that holds exclusive
/// mutable borrow of [`Link`](crate::protocol::link::Link)
#[macro_export]
macro_rules! warn_nowait {
    ($($arg:tt)*) => {{
        use $crate::log_nowait;
        log_nowait!(Warn, $($arg)*);
    }};
}

/// Sends an error log message, waiting if the log channel is full.
///
/// # Panics
/// This macro will panic at runtime if called inside a context that holds exclusive
/// mutable borrow of [`Link`](crate::protocol::link::Link)
#[macro_export]
macro_rules! err {
    ($($arg:tt)*) => {{
        use $crate::log;
        log!(Error, $($arg)*);
    }};
}

/// Sends an error log message without waiting.
///
/// The message is discarded if the log channel is full.
///
/// # Panics
/// This macro will panic at runtime if called inside a context that holds exclusive
/// mutable borrow of [`Link`](crate::protocol::link::Link)
#[macro_export]
macro_rules! err_nowait {
    ($($arg:tt)*) => {{
        use $crate::log_nowait;
        log_nowait!(Error, $($arg)*);
    }};
}
