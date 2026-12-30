//! Basic geometric types used by the motion planner and executor.

use core::ops::Not;

use emblize::types::Vec4;

/// Identifies one of the two motion axes.
#[derive(Default, PartialEq, Eq, Clone, Copy)]
pub enum Axis {
    #[default]
    X,
    Y,
}

/// Represents the logical direction of motion along an axis.
///
/// The numeric representation is used where a compact boolean-like value is
/// useful, such as when interfacing with hardware direction signals.
#[repr(u8)]
#[derive(Clone, Copy, PartialEq, Eq, Default)]
pub enum AxisSign {
    Negative = 0,
    #[default]
    Positive = 1,
}

impl AxisSign {
    #[inline(always)]
    pub fn is_positive(self) -> bool {
        self as u8 != 0
    }

    #[inline(always)]
    pub fn is_negative(self) -> bool {
        self as u8 == 0
    }

    #[inline(always)]
    pub fn as_bool(self) -> bool {
        self as u8 != 0
    }
}

impl Not for AxisSign {
    type Output = Self;

    fn not(self) -> Self::Output {
        match self {
            AxisSign::Positive => AxisSign::Negative,
            AxisSign::Negative => AxisSign::Positive,
        }
    }
}

/// Defines the rectangular motion boundary.
///
/// The four values represent the limits along the Y and X axes respectively:
/// `up`, `right`, `down`, and `left`.
#[derive(Clone, Copy)]
pub struct Boundary {
    up: f32,
    right: f32,
    down: f32,
    left: f32,
}

impl Boundary {
    pub const fn new(up: f32, right: f32, down: f32, left: f32) -> Self {
        Self {
            up,
            right,
            down,
            left,
        }
    }

    /// Returns `true` if `(x, y)` falls outside this boundary.
    pub fn is_out_of_bounds(&self, x: f32, y: f32) -> bool {
        x < self.left || x > self.right || y < self.up || y > self.down
    }
}

// Vec4 is used as the serializable representation of the boundary.
impl From<Boundary> for Vec4<f32> {
    // Clockwise order.
    fn from(value: Boundary) -> Self {
        Vec4 {
            x: value.up,
            y: value.right,
            z: value.down,
            w: value.left,
        }
    }
}
