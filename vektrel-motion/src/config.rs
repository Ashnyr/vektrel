//! Configuration types for the motion subsystem.

use crate::geometry::Boundary;

/// Backlash compensation in motor steps for each axis.
///
/// Applied whenever an axis reverses direction. See
/// `MotionExecutor::commit_prepared`.
#[derive(Clone, Copy)]
pub struct BacklashConfig {
    pub x_steps: u16,
    pub y_steps: u16,
}

impl BacklashConfig {
    pub const fn new(x_steps: u16, y_steps: u16) -> Self {
        Self { x_steps, y_steps }
    }
}

/// Configuration parameters for the motion subsystem.
///
/// Shared by both `MotionPlanner` and `MotionExecutor`, built once at
/// startup from the machine's physical calibration.
#[derive(Clone, Copy)]
pub struct MotionConfig {
    pub steps_per_mm: f32,
    pub acceleration: f32,
    pub boundary: Boundary,

    /// `None` disables backlash compensation entirely.
    pub backlash: Option<BacklashConfig>,
}
