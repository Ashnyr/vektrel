use core::f32;

use emblize::types::Vec2;

use crate::{
    Error,
    block::Block,
    buffer::RingBuffer,
    config::MotionConfig,
    geometry::{Axis, AxisSign},
};

/// Converts target positions into velocity-planned motion blocks.
///
/// `MotionPlanner` owns the block queue and is responsible for everything
/// that happens *before* a block is executed: converting a target position
/// into steps, determining how fast the machine is allowed to enter and
/// exit each block, and keeping those speeds consistent across the entire
/// queued path.
///
/// It does not know anything about timers, interrupts, or how a block is
/// turned into step pulses. That is [`crate::executor::MotionExecutor`]'s
/// job. Splitting the two allows the planner to perform relatively
/// expensive work, such as square roots, trigonometry, and a two-pass
/// recalculation over the whole buffer, without ever running inside the
/// step-timing hot path.
pub struct MotionPlanner<const CAP: usize> {
    pub position: Vec2<f32>,
    config: MotionConfig,

    block_buffer: RingBuffer<CAP, Block>,

    // Direction and target speed of the previously planned block, kept
    // around so the next call to `plan_target` can work out the angle
    // between the new segment and the one before it (needed for junction
    // deviation) without having to look the previous block up in the
    // buffer.
    prev_unit_vec: (f32, f32),
    prev_nominal_speed_sqr: f32,

    // Index of the last block whose entry speed is final. Blocks after `planned`
    // may still be revised by `plan_target`; blocks at or before it are settled.
    // This avoids recalculating the entire buffer on each new block and defines
    // which blocks are safe to hand off for execution. `flush` sets it to `tail`,
    // settling all currently queued blocks.
    planned: usize,
}

/// Result of successfully planning a target.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PlanResult {
    /// A motion block was created and enqueued.
    Enqueued,

    /// The target produced no motion block because it quantized to zero steps.
    NoOp,
}

impl<const CAP: usize> MotionPlanner<CAP> {
    pub fn new(config: MotionConfig) -> Self {
        Self {
            position: Vec2::new(0.0, 0.0),
            config,

            block_buffer: RingBuffer::new(),
            prev_unit_vec: (0.0, 0.0),
            // Treated as infinite so the very first block isn't limited
            // by a "previous nominal speed" that doesn't exist yet.
            prev_nominal_speed_sqr: f32::INFINITY,
            planned: 0,
        }
    }

    pub const fn capacity(&self) -> usize {
        CAP
    }

    pub fn buffer_len(&self) -> usize {
        self.block_buffer.len()
    }

    pub fn peek_block(&self) -> Option<&Block> {
        self.block_buffer.peek()
    }

    pub fn peek_second_block(&self) -> Option<&Block> {
        self.block_buffer.peek_second()
    }

    /// Blocks at the front of the queue that are fully planned: their entry
    /// speed and their exit speed (the next block's entry speed) are both
    /// final. Counts blocks strictly before `planned`, since the block at
    /// `planned` itself has a final entry speed but its successor might not
    /// yet, so its exit speed could still change.
    pub fn settled_count(&self) -> usize {
        (self.planned + CAP - self.block_buffer.head) % CAP
    }

    /// The front block and its exit speed, if it is fully planned.
    pub fn peek_settled(&self) -> Option<(Block, f32)> {
        if self.settled_count() == 0 {
            return None;
        }
        let block = *self.block_buffer.peek()?;
        // No second block only happens after a flush: the path ends here.
        let exit = self
            .block_buffer
            .peek_second()
            .map_or(0.0, |b| b.entry_speed_sqr);
        Some((block, exit))
    }

    /// Declares that the path ends after the newest block: every queued
    /// block becomes final (even the newest one, whose entry speed already
    /// assumes it must be able to stop within its own length), and the next
    /// block that arrives must start from rest.
    pub fn flush(&mut self) {
        self.planned = self.block_buffer.tail;
        self.prev_nominal_speed_sqr = 0.0; // forces max_entry_speed_sqr = 0 for the next block
    }

    /// Removes and returns the block at the front of the queue.
    ///
    /// Keeps `planned` from falling behind `head`: once the block it points
    /// to leaves the queue, it has to move forward with it, since `planned`
    /// is only ever meaningful as an index into blocks that are still queued.
    pub fn dequeue_block(&mut self) -> Option<Block> {
        let old_head = self.block_buffer.head;
        let block = self.block_buffer.dequeue()?;

        if self.planned == old_head {
            self.planned = self.block_buffer.head;
        }
        Some(block)
    }

    fn planner_recalculate(&mut self) {
        // Every block has a `max_entry_speed_sqr`, a hard ceiling set when
        // the block was created from the feedrate, junction angle, and previous
        // block's nominal speed. It cannot be exceeded. What this function
        // determines is the *actual* entry speed each block should use. This
        // can be lower than that ceiling if the block is too short to reach it,
        // either because there is not enough room to accelerate up to it or
        // because there is not enough room to brake back down before the next
        // corner.
        //
        // This is done in two passes because the two constraints point
        // in opposite directions along the queue: braking constraints are
        // only knowable by looking at what comes *after* a block, and
        // acceleration constraints are only knowable by looking at what
        // came *before* it. A single forward or backward sweep can't see
        // both at once.

        let newest = self.block_buffer.prev(self.block_buffer.tail);

        // The newest block is the settled one: it follows a full stop, so
        // there is nothing left to decide.
        if newest == self.planned {
            return;
        }

        // -----------------------------------------------------------------------------
        // Backward pass
        //
        // Walk from the newest block toward `planned`, limiting each
        // block's entry speed so it has enough distance to decelerate
        // down to the entry speed already settled for the block after
        // it. This is what prevents the planner from asking the machine
        // to enter a sharp corner too fast to actually stop in time.
        // -----------------------------------------------------------------------------

        let b = self.block_buffer.get_mut(newest);
        b.entry_speed_sqr = b
            .max_entry_speed_sqr
            .min(2.0 * b.acceleration * b.millimeters);
        let mut next_entry = b.entry_speed_sqr;

        let mut i = self.block_buffer.prev(newest);
        while i != self.planned {
            let b = self.block_buffer.get_mut(i);
            if b.entry_speed_sqr != b.max_entry_speed_sqr {
                b.entry_speed_sqr =
                    (next_entry + 2.0 * b.acceleration * b.millimeters).min(b.max_entry_speed_sqr);
            }
            next_entry = b.entry_speed_sqr;
            i = self.block_buffer.prev(i);
        }

        // -----------------------------------------------------------------------------
        // Forward pass
        //
        // Walk from `planned` toward the newest block, raising each block's
        // entry speed as far as acceleration and the backward pass's ceiling
        // allow. `planned` itself is advanced past any block that reaches its
        // ceiling here, since that block's entry speed can no longer change,
        // regardless of what gets appended to the queue later. This keeps the
        // backward pass above from having to walk the entire buffer on every
        // call.
        // -----------------------------------------------------------------------------

        let mut cur = self.planned;
        while cur != newest {
            let nxt = self.block_buffer.next(cur);
            let (cur_entry, acc, mm) = {
                let b = self.block_buffer.get(cur);
                (b.entry_speed_sqr, b.acceleration, b.millimeters)
            };
            let n = self.block_buffer.get_mut(nxt);

            if cur_entry < n.entry_speed_sqr {
                let reachable = cur_entry + 2.0 * acc * mm;
                if reachable < n.entry_speed_sqr {
                    // Limited by acceleration alone: it depends only on blocks
                    // that are already final, and appending blocks can only
                    // relax braking limits, never tighten them. Final.
                    n.entry_speed_sqr = reachable;
                    self.planned = nxt;
                }
            }

            // At its ceiling: nothing appended later can change it.
            if n.entry_speed_sqr == n.max_entry_speed_sqr {
                self.planned = nxt;
            }
            cur = nxt;
        }
    }

    /// Plans a movement from the current position to `target`.
    ///
    /// Converts the movement into a discrete step block, computes its geometric
    /// and velocity constraints, appends it to the block buffer, and recalculates
    /// the reachable entry-speed profile. Returns `PlanResult::NoOp` without
    /// touching the buffer when `target` matches the current position exactly:
    /// such a move has no steps to take, and without this check it would
    /// silently consume a queue slot and a host credit that nothing would ever
    /// complete.
    pub fn plan_target(&mut self, target: Vec2<f32>, feedrate: f32) -> Result<PlanResult, Error> {
        let mut block = Block {
            acceleration: self.config.acceleration,
            ..Default::default()
        };

        let dx = target.x - self.position.x;
        let dy = target.y - self.position.y;

        let steps_x_total = libm::roundf(dx * self.config.steps_per_mm) as i32;
        let steps_y_total = libm::roundf(dy * self.config.steps_per_mm) as i32;

        block.direction.0 = if steps_x_total >= 0 {
            AxisSign::Positive
        } else {
            AxisSign::Negative
        };
        block.direction.1 = if steps_y_total >= 0 {
            AxisSign::Positive
        } else {
            AxisSign::Negative
        };

        let abs_x = steps_x_total.unsigned_abs();
        let abs_y = steps_y_total.unsigned_abs();

        // Bresenham-style: the major axis takes one step every tick, the
        // minor axis takes a step whenever its accumulated error catches
        // up. `MotionExecutor::tick` is what actually walks this.
        block.major_axis = if abs_x >= abs_y { Axis::X } else { Axis::Y };
        block.minor_axis = if block.major_axis == Axis::X {
            Axis::Y
        } else {
            Axis::X
        };

        block.major_steps = abs_x.max(abs_y);
        block.minor_steps = abs_x.min(abs_y);

        let millimeters: f32 = libm::sqrtf(dx * dx + dy * dy);

        if block.major_steps == 0 {
            return Ok(PlanResult::NoOp);
        };

        let unit = (dx / millimeters, dy / millimeters);

        block.millimeters = millimeters;

        // Junction deviation: how fast the machine is allowed to move
        // through the corner between this block and the previous one
        // without deviating from the programmed path by more than
        // `JUNCTION_DEVIATION` millimeters.
        //
        // `junction_cos` is the cosine of the angle between the *reversed*
        // direction of the previous segment and the direction of this one.
        // In other words, it represents the interior angle of the corner,
        // not the angle between the two direction vectors as drawn. A straight
        // line with no turn gives cos = -1, while a full reversal gives cos = 1.
        // Getting this sign backwards makes the two special cases below swap,
        // which silently turns every gentle corner into a full stop.
        //
        // `junction_cos` is mathematically bounded to [-1, 1], but two
        // unit vectors computed in f32 can drift a hair outside that
        // range. The clamp exists because `sqrtf` of a negative number
        // produced by that drift returns NaN, which then poisons every
        // speed calculation for the block silently.
        let junction_cos =
            (-(unit.0 * self.prev_unit_vec.0 + unit.1 * self.prev_unit_vec.1)).clamp(-1.0, 1.0);

        block.nominal_speed_sqr = feedrate * feedrate;

        if self.block_buffer.is_empty() {
            block.entry_speed_sqr = 0.0;
            block.max_junction_speed_sqr = 0.0;
        } else {
            block.max_junction_speed_sqr = if junction_cos < -0.999999 {
                // Straight line: no geometric limit from the corner itself.
                block.nominal_speed_sqr
            } else if junction_cos > 0.999999 {
                // Full reversal: the machine must stop.
                0.0
            } else {
                // sin(theta/2) derived from the half-angle identity, used
                // instead of computing theta directly with acos + sin.
                // JUNCTION_DEVIATION is the maximum distance (mm) the
                // path is allowed to deviate from the programmed corner;
                // smaller values force slower, tighter corners.
                let sin_d2 = libm::sqrtf(0.5 * (1.0 - junction_cos));
                const JUNCTION_DEVIATION: f32 = 0.02;
                (block.acceleration * JUNCTION_DEVIATION * sin_d2) / (1.0 - sin_d2)
            };
        }

        // The entry speed this block could reach is bounded by three
        // independent factors: the speed allowed by the corner, the speed
        // programmed for the block, and the speed at which the previous block
        // was already committed to running. `planner_recalculate` can only
        // lower this value further to account for available braking distance.
        // It never raises it above this ceiling.
        block.max_entry_speed_sqr = block
            .max_junction_speed_sqr
            .min(block.nominal_speed_sqr)
            .min(self.prev_nominal_speed_sqr);

        self.prev_unit_vec = unit;
        self.prev_nominal_speed_sqr = block.nominal_speed_sqr;
        self.position = target;

        self.block_buffer.enqueue(block)?;

        self.planner_recalculate();

        Ok(PlanResult::Enqueued)
    }
}
