//! Default configuration for the firmware motion and tool subsystems.

use vektrel_motion::{
    config::{BacklashConfig, MotionConfig},
    geometry::Boundary,
};

// The ring buffer reserves one slot to distinguish full from empty.
// Therefore, the usable capacity is PLANNER_CAPACITY - 1.
pub const PLANNER_CAPACITY: usize = 33;

pub const BASE_FEED_RATE: f32 = 20.0;
pub const HOMING_SPEED: f32 = 20.0;

pub const TOOL_UP_DEGREES: f32 = 20.0;
pub const TOOL_DOWN_DEGREES: f32 = 45.0;

pub const MOTION_CONFIG: MotionConfig = MotionConfig {
    steps_per_mm: 80.0,
    acceleration: 450.0,
    boundary: Boundary::new(210.0, 320.0, 0.0, 0.0),
    backlash: Some(BacklashConfig::new(12, 12)),
};
