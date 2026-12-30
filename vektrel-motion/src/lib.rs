//! Motion planning and execution for a two-axis stepper machine.
//!
//! This crate is split into two halves with distinct responsibilities:
//! [`planner`] turns target positions into speed-constrained blocks
//! (junction deviation, entry/exit speed propagation across the queue),
//! and [`executor`] turns those blocks into actual step timing
//! (Bresenham stepping, Austin's acceleration recurrence, backlash
//! takeup). The planner can afford square roots and trigonometric
//! functions; the parts of the executor that run inside a timer ISR
//! cannot afford that computational cost.
//!
//! [`block`] and [`buffer`] are the shared data these two communicate
//! through, a `Block` on the way in, a `BlockExecution` on the way out,
//! both stored in a fixed-size [`buffer::RingBuffer`] so nothing in this
//! crate allocates. [`geometry`] and [`config`] provide the supporting
//! types (axes, directions, machine calibration) used throughout.

#![no_std]

pub mod block;
pub mod buffer;
pub mod config;
pub mod error;
pub mod executor;
pub mod geometry;
pub mod planner;

pub use error::Error;
