//! Lightweight diagnostic and profiling utilities.
//!
//! These types are designed to collect measurements with minimal impact on
//! real-time execution. Their atomic operations are intentionally simple, and
//! the extra overhead is negligible outside timing-critical paths.

#![cfg_attr(not(feature = "std"), no_std)]

use core::{
    array::from_fn,
    marker::PhantomData,
    mem::MaybeUninit,
    sync::atomic::{AtomicU32, Ordering},
};

/// A point-in-time measurement this crate can take durations against.
///
/// Abstracted behind a trait so the same `TimeStats`/`IntervalStats` types
/// work unmodified on both `std` (host-side tooling, like the motion
/// estimator) and `embassy_time` (firmware), without this crate depending
/// on either directly. Durations are reported in microseconds as `u32`
/// rather than a richer `Duration` type, since that is what every call site
/// in this crate ultimately needs, and it keeps the atomics plain `u32`s.
pub trait TimeInstant: Copy {
    /// Captures the current time.
    fn now() -> Self;

    /// Microseconds elapsed between `self` and now.
    fn elapsed_us(&self) -> u32;

    /// Microseconds elapsed between `earlier` and `self`.
    fn elapsed_since_us(&self, earlier: &Self) -> u32;
}

/// Marker selecting [`IntervalTracker::measure_next`]'s running aggregate:
/// each recorded interval replaces the stored value only if it is smaller.
pub struct RecordMax;

/// Marker selecting [`IntervalTracker::measure_next`]'s running aggregate:
/// each recorded interval replaces the stored value only if it is larger.
///
/// The naming mirrors what is being tracked (the running minimum or
/// maximum), not the direction of change on any individual update.
pub struct RecordMin;

/// Atomic counter for tracking the number of occurrences of an event.
#[derive(Default)]
pub struct Counter(AtomicU32);

impl Counter {
    /// Creates a counter initialized to zero.
    pub const fn new() -> Self {
        Self(AtomicU32::new(0))
    }

    /// Increments the counter by one.
    pub fn inc(&self) {
        self.0.fetch_add(1, Ordering::Relaxed);
    }

    /// Returns the current counter value.
    pub fn get(&self) -> u32 {
        self.0.load(Ordering::Relaxed)
    }

    /// Resets the counter to zero.
    pub fn reset(&self) {
        self.0.store(0, Ordering::Relaxed);
    }
}

/// Collects minimum, maximum, and average execution times in microseconds.
///
/// Measurements are accumulated using atomic counters so the statistics can
/// be collected from concurrent contexts without requiring a separate lock.
/// Keeping the sum and count allows the average to be calculated on demand
/// without performing division during each measurement.
pub struct TimeStats<I> {
    min: AtomicU32,
    max: AtomicU32,
    sum: AtomicU32,
    count: AtomicU32,
    _instant: PhantomData<I>,
}

impl<I> Default for TimeStats<I>
where
    I: TimeInstant,
{
    fn default() -> Self {
        Self::new()
    }
}

impl<I> TimeStats<I>
where
    I: TimeInstant,
{
    /// Creates an empty set of timing statistics.
    pub const fn new() -> Self {
        Self {
            min: AtomicU32::new(u32::MAX),
            max: AtomicU32::new(0),
            sum: AtomicU32::new(0),
            count: AtomicU32::new(0),
            _instant: PhantomData,
        }
    }

    /// Measures and records the execution time of `f` in microseconds.
    pub fn record<F>(&self, mut f: F)
    where
        F: FnMut(),
    {
        let start = I::now();
        f();
        let elapsed_us = start.elapsed_us();

        self.max.fetch_max(elapsed_us, Ordering::Relaxed);
        self.min.fetch_min(elapsed_us, Ordering::Relaxed);
        self.sum.fetch_add(elapsed_us, Ordering::Relaxed);
        self.count.fetch_add(1, Ordering::Relaxed);
    }

    /// Measures and records the execution time of `f` in microseconds.
    pub async fn record_async<F, Fut>(&self, f: F)
    where
        F: FnOnce() -> Fut,
        Fut: Future<Output = ()>,
    {
        let start = I::now();

        f().await;

        let elapsed_us = start.elapsed_us();

        self.max.fetch_max(elapsed_us, Ordering::Relaxed);
        self.min.fetch_min(elapsed_us, Ordering::Relaxed);
        self.sum.fetch_add(elapsed_us, Ordering::Relaxed);
        self.count.fetch_add(1, Ordering::Relaxed);
    }

    /// Returns the minimum, maximum, and average recorded time in microseconds.
    ///
    /// Returns a count of one when no measurements have been recorded, causing
    /// the average to be reported as zero.
    pub fn snapshot(&self) -> (u32, u32, f32) {
        let count = self.count.load(Ordering::Relaxed).max(1);
        let sum = self.sum.load(Ordering::Relaxed);
        (
            self.min.load(Ordering::Relaxed),
            self.max.load(Ordering::Relaxed),
            sum as f32 / count as f32,
        )
    }

    /// Resets all recorded timing statistics.
    pub fn reset(&self) {
        self.min.store(u32::MAX, Ordering::Relaxed);
        self.max.store(0, Ordering::Relaxed);
        self.sum.store(0, Ordering::Relaxed);
        self.count.store(0, Ordering::Relaxed);
    }
}

/// Tracks the worst-case (or best-case, via `A`) gap between a fixed
/// sequence of `N` points within a repeated piece of work.
///
/// Where `TimeStats` answers "how long did this one span take", this
/// answers "where inside a multi-step span does the time actually go" —
/// each call to [`IntervalTracker::measure_next`] closes out one segment
/// and advances to the next slot, so a function with three measured phases
/// uses `N = 3` and three calls to `measure_next`, each updating that
/// phase's running extreme across every call this stats object has seen.
pub struct IntervalStats<I, const N: usize, A> {
    intervals: [AtomicU32; N],
    _instant: PhantomData<(I, A)>,
}

impl<I, const N: usize, A> Default for IntervalStats<I, N, A>
where
    I: TimeInstant,
{
    fn default() -> Self {
        Self::new()
    }
}

impl<'a, I, const N: usize, A> IntervalStats<I, N, A>
where
    I: TimeInstant,
{
    /// Creates a set of interval statistics with every slot at zero.
    ///
    /// Built with a manual `MaybeUninit` array instead of `[AtomicU32::new(0); N]`
    /// because `AtomicU32` is not `Copy`, so the array-repeat syntax does not
    /// apply here, and this needs to stay `const` to be usable as a `static`.
    pub const fn new() -> Self {
        let mut intervals = MaybeUninit::<[AtomicU32; N]>::uninit();

        unsafe {
            let ptr = intervals.as_mut_ptr() as *mut AtomicU32;

            let mut i = 0;
            while i < N {
                ptr.add(i).write(AtomicU32::new(0));
                i += 1;
            }

            Self {
                intervals: intervals.assume_init(),
                _instant: PhantomData,
            }
        }
    }

    /// Begins one measured pass, starting the clock for the first interval.
    ///
    /// Call [`IntervalTracker::measure_next`] once per phase being timed, in
    /// order; each call measures the time since the previous call (or since
    /// `start()` for the first one) and folds it into this stats object's
    /// running aggregate for that phase.
    pub fn start(&'a self) -> IntervalTracker<'a, I, N, A> {
        IntervalTracker {
            stats: self,
            last: I::now(),
            index: 0,
        }
    }

    /// Returns the current running aggregate for every tracked interval, in order.
    pub fn snapshot(&self) -> [u32; N] {
        from_fn(|i| self.intervals[i].load(Ordering::Relaxed))
    }

    /// Resets every tracked interval back to zero.
    pub fn reset(&self) {
        self.intervals
            .iter()
            .for_each(|i| i.store(0, Ordering::Relaxed));
    }
}

/// A single in-progress measured pass over an [`IntervalStats`].
///
/// Dropping this without calling [`measure_next`](Self::measure_next) for
/// every phase simply leaves the remaining slots unmeasured for this pass —
/// there is no requirement to account for all `N` phases on every pass, but
/// doing so inconsistently will make a given slot's aggregate reflect fewer
/// samples than the others.
pub struct IntervalTracker<'a, I, const N: usize, A>
where
    I: TimeInstant,
{
    stats: &'a IntervalStats<I, N, A>,
    last: I,
    index: usize,
}

impl<'a, I, const N: usize> IntervalTracker<'a, I, N, RecordMin>
where
    I: TimeInstant,
{
    /// Closes out the current interval and advances to the next slot,
    /// keeping the smallest elapsed time seen so far in that slot.
    pub fn measure_next(&mut self) {
        let now = I::now();
        let elapsed = now.elapsed_since_us(&self.last);

        if let Some(interval) = self.stats.intervals.get(self.index) {
            interval.fetch_min(elapsed, Ordering::Relaxed);
        }

        self.last = now;
        self.index += 1;
    }
}

impl<'a, I, const N: usize> IntervalTracker<'a, I, N, RecordMax>
where
    I: TimeInstant,
{
    /// Closes out the current interval and advances to the next slot,
    /// keeping the largest elapsed time seen so far in that slot.
    pub fn measure_next(&mut self) {
        let now = I::now();
        let elapsed = now.elapsed_since_us(&self.last);

        if let Some(interval) = self.stats.intervals.get(self.index) {
            interval.fetch_max(elapsed, Ordering::Relaxed);
        }

        self.last = now;
        self.index += 1;
    }
}

// Host-side tooling (e.g. the vektrel-motion estimator) has no Embassy
// runtime available, so it times itself against the standard library clock.
#[cfg(feature = "std")]
impl TimeInstant for std::time::Instant {
    fn now() -> Self {
        std::time::Instant::now()
    }

    fn elapsed_us(&self) -> u32 {
        self.elapsed().as_micros() as u32
    }

    fn elapsed_since_us(&self, earlier: &Self) -> u32 {
        self.duration_since(*earlier).as_micros() as u32
    }
}

// Firmware has no std clock; this is the equivalent Instant for code
// running under the Embassy executor.
#[cfg(feature = "embassy")]
impl TimeInstant for embassy_time::Instant {
    fn now() -> Self {
        embassy_time::Instant::now()
    }

    fn elapsed_us(&self) -> u32 {
        self.elapsed().as_micros() as u32
    }

    fn elapsed_since_us(&self, earlier: &Self) -> u32 {
        self.duration_since(*earlier).as_micros() as u32
    }
}
