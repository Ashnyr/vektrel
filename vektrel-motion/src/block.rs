use fixed::types::I24F8;

use crate::geometry::{Axis, AxisSign};

/// A planned movement containing geometry and speed constraints.
///
/// Timing information is added later when the block is prepared for
/// execution.
///
/// This is what `MotionPlanner` produces and stores in the queue. It
/// does not know how fast it will actually run until
/// `planner_recalculate` settles `entry_speed_sqr`, and it does not know
/// anything about step timing. That is `BlockExecution`'s job, which is
/// built from this once the block is about to run.
#[derive(Clone, Copy, Default)]
pub struct Block {
    pub major_steps: u32,
    pub minor_steps: u32,
    pub major_axis: Axis,
    pub minor_axis: Axis,

    /// Speed (squared) this block will actually enter at. Starts out
    /// equal to `max_entry_speed_sqr` and can only be lowered from there
    /// by `planner_recalculate`, never raised.
    pub entry_speed_sqr: f32,

    /// Hard ceiling on `entry_speed_sqr`, whichever is lowest of the
    /// junction limit, the programmed feedrate, and the previous block's
    /// nominal speed. Set once in `plan_target` and never touched again.
    pub max_entry_speed_sqr: f32,

    /// How fast the corner into this block allows travel without
    /// deviating from the path by more than the configured junction
    /// deviation. See the derivation in `plan_target`.
    pub max_junction_speed_sqr: f32,

    /// Target cruising speed (squared). feedrate^2
    pub nominal_speed_sqr: f32,

    pub acceleration: f32,
    pub direction: (AxisSign, AxisSign),
    pub millimeters: f32,
}

/// The timing/stepping half of a block - what `MotionExecutor` actually
/// walks through, one tick at a time.
///
/// Built from a `Block` by `compute_trapezoid`, once its neighbors'
/// speeds are known well enough to work out where acceleration ends and
/// deceleration begins.
#[derive(Clone, Copy)]
pub struct BlockExecution {
    pub minor_steps: i32,
    pub major_steps: i32,
    pub major_axis: Axis,
    pub minor_axis: Axis,

    /// Step count at which the acceleration phase ends (cruise begins,
    /// or deceleration begins if there's no cruise).
    pub accel_until: i32,

    /// Step count at which deceleration should start. Equal to
    /// `accel_until` when the block never reaches cruise speed
    /// (triangle profile instead of trapezoid).
    pub decel_from: i32,

    /// Bresenham error accumulator for the minor axis.
    pub error: i32,
    pub steps_done: i32,
    
    pub exit_n: i32,
    pub cruise_interval: I24F8,

    /// Step interval this block should hand off at, precomputed so
    /// deceleration can be clamped to it directly instead of trusting
    /// Austin's recurrence to land there on its own. `None` means the
    /// block is meant to end at a full stop.
    pub exit_step_interval: Option<I24F8>,
}
