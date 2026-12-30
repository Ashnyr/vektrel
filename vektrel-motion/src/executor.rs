use fixed::types::I24F8;

use crate::{
    Error,
    block::{Block, BlockExecution},
    buffer::RingBuffer,
    config::MotionConfig,
    geometry::{Axis, AxisSign},
};

/// Which timing model `MotionExecutor::tick` is currently following.
///
/// The two modes exist because homing has no planned path to follow,
/// it just needs to move an axis at a fixed speed until a limit switch
/// triggers, so it has no use for acceleration, entry/exit speeds, or
/// any of the trapezoidal machinery below.
#[derive(Default, PartialEq, Eq)]
pub enum PlannerMode {
    /// Executing planned blocks with the trapezoidal accel/decel profile.
    #[default]
    Trapezoidal,
    /// Fixed-speed motion used during homing, with no acceleration phase.
    ConstantVelocity,
}

/// Steps still owed to an axis to take up mechanical backlash before its
/// motion becomes real travel.
///
/// When an axis reverses direction, the first few motor steps only remove
/// slack in the belt/lead-screw/coupling rather than actually moving the
/// carriage. This struct tracks how many "free" steps are left to issue
/// before the axis can be trusted to be where the step count says it is.
/// These steps are issued at a fixed cadence, outside of the trapezoidal
/// profile, they're not part of the programmed feedrate, just mechanical
/// setup.
struct BacklashTakeup {
    steps_x_remaining: u16,
    steps_y_remaining: u16,
}

/// A block prepared for execution, along with the direction each axis
/// should move in and, if this block starts from a dead stop, the restart
/// timing for Austin's recurrence.
///
/// See [`MotionExecutor::prepare`] and [`MotionExecutor::commit_prepared`].
pub type PreparedBlock = (BlockExecution, AxisSign, AxisSign, Option<(I24F8, i32)>);

/// Turns a planned [`Block`] into step pulses, one tick at a time.
///
/// `MotionExecutor` is the execution-side counterpart to
/// [`crate::planner::MotionPlanner`]. It owns everything that has to run
/// inside the step-timing hot path: Bresenham stepping, the
/// acceleration/deceleration recurrence, and backlash takeup. It does not
/// perform any of the planning math, such as junction deviation or
/// entry-speed propagation, because the planner has already resolved that
/// before a block gets here.
///
/// Blocks are prepared ahead of time with [`Self::prepare`], from a
/// task or context outside the ISR, and only handed over to the live
/// execution state with [`Self::commit_prepared`] once the ISR actually
/// needs them. This keeps the expensive trapezoid calculation, including
/// square roots and divisions, out of the interrupt handler. By the time
/// the ISR needs the next block, the work is usually already done.
pub struct MotionExecutor {
    pub config: MotionConfig,
    pub mode: PlannerMode,

    pub current_block: Option<BlockExecution>,

    pub prepared: RingBuffer<5, PreparedBlock>,

    backlash_takeup: Option<BacklashTakeup>,
    last_x_dir: AxisSign,
    last_y_dir: AxisSign,

    /// Current delay, in microseconds, before the next step. Austin's
    /// recurrence advances it toward the target speed of the current phase:
    /// acceleration, deceleration, or the backlash takeup cadence.
    pub step_interval: I24F8,

    /// Iteration index of Austin's stepper acceleration recurrence.
    ///
    /// This is not a step counter for the current block. It is the
    /// recurrence's own notion of how many acceleration steps have been
    /// taken since the interval was last derived from rest. It persists
    /// across `tick()` calls and across block boundaries, and is only reset
    /// when a block starts from rest (see `restart` in [`Self::prepare`]).
    /// The recurrence can only compute the *next* interval from the
    /// *current* one plus `n`; it has no independent notion of absolute
    /// velocity, so restarting it anywhere else introduces a discontinuity
    /// in the step timing.
    pub n: i32,
}

/// A step interval expressed the way the timer wants it: whole microseconds.
pub struct StepInterval {
    pub micros: u64,
}

/// Works out how many steps of `block` should be spent accelerating and
/// how many decelerating, given the entry speed already fixed by the
/// planner and the exit speed this block is expected to hand off to the
/// next one.
///
/// This is plain trapezoidal motion profiling: given entry/exit speeds
/// and a target (nominal) speed, find the acceleration and deceleration
/// distances required, in mm, then convert those to step counts. If the
/// block is too short to reach the nominal speed at all, the profile
/// degrades to a triangle - accelerate until the midpoint speed the
/// block's length actually allows, then immediately start decelerating.
///
/// Velocities are kept squared throughout (`_sqr` fields), so this
/// function never needs a square root to compare or combine them.
/// `sqrtf` only appears below when a squared value must be converted
/// into an actual step interval.
fn compute_trapezoid(
    exec: &mut BlockExecution,
    block: &Block,
    exit_speed_sqr: f32,
    tpm: f32,
) {
    let a2 = block.acceleration * 2.0;
    exec.exit_n = (exit_speed_sqr * tpm / a2) as i32;
    exec.cruise_interval = I24F8::from_num(1_000_000.0 / (libm::sqrtf(block.nominal_speed_sqr) * tpm));

    let v_entry2 = block.entry_speed_sqr;
    let v_exit2 = exit_speed_sqr;
    let v_nom2 = block.nominal_speed_sqr;

    let mm = block.millimeters;

    // v^2 = u^2 + 2as, rearranged for distance: s = (v^2 - u^2) / 2a.
    let accel_dist = (v_nom2 - v_entry2) / a2;
    let decel_dist = (v_nom2 - v_exit2) / a2;

    if accel_dist + decel_dist < mm {
        // The block is long enough to reach nominal speed and hold it
        // for a cruise phase between accel_until and decel_from.
        exec.accel_until = (accel_dist * tpm) as i32;
        exec.decel_from = ((mm - decel_dist) * tpm) as i32;
    } else {
        // Not long enough to cruise. Solve for the peak speed the block
        // can actually reach by treating the whole block as one
        // acceleration phase followed immediately by one deceleration
        // phase, with no plateau. Use that speed as both the acceleration
        // and deceleration boundary. This produces a pure triangular profile.
        let v_peak2 = (a2 * mm + v_entry2 + v_exit2) / 2.0;

        let accel_dist = (v_peak2 - v_entry2) / a2;

        let accel_steps = (accel_dist * tpm) as i32;

        exec.accel_until = accel_steps;
        exec.decel_from = accel_steps;
    }

    // Deceleration below is driven by Austin's recurrence run in reverse,
    // which is only exact when it is counting down to a dead stop (`n=0`).
    // For any other target speed, it overshoots during the last few steps
    // before settling. See `update_step_interval`. Rather than trying to
    // feed the recurrence a fractional offset to compensate, which breaks
    // down at low exit speeds because the required offset rounds to zero,
    // the actual target interval is precomputed here and used as a hard
    // ceiling during deceleration. Whatever the recurrence produces, it
    // is never allowed to overshoot the interval at which this block is
    // actually supposed to exit.
    exec.exit_step_interval = if exit_speed_sqr > 0.0 {
        let exit_speed = libm::sqrtf(exit_speed_sqr);
        let step_speed = exit_speed * tpm;
        Some(I24F8::from_num(1_000_000.0 / step_speed))
    } else {
        // Exit speed is genuinely zero. The block is meant to end at a
        // stop, so there is no ceiling to clamp to. Letting the recurrence
        // run to `MAX_STEP_INTERVAL_US` is correct here.
        None
    };
}

impl MotionExecutor {
    pub fn new(config: MotionConfig) -> Self {
        Self {
            config,
            mode: PlannerMode::default(),
            current_block: None,

            prepared: RingBuffer::new(),

            backlash_takeup: None,
            last_x_dir: AxisSign::Positive,
            last_y_dir: AxisSign::Positive,

            step_interval: I24F8::default(),
            n: 0,
        }
    }

    /// Switches to constant-velocity mode at a fixed speed, used for homing.
    pub fn linear_setup(&mut self, speed_mm_s: f32) {
        let speed_steps = speed_mm_s * self.config.steps_per_mm;
        let interval_us = (1_000_000.0 / speed_steps) as i32;

        self.mode = PlannerMode::ConstantVelocity;
        self.step_interval = I24F8::from_num(interval_us);
    }

    /// Advances execution by one step and returns the delay before the
    /// next call, along with which axes should step and whether the
    /// current block just finished.
    ///
    /// Must be called from the timer ISR: this is the only place
    /// `current_block` is consumed and (usually) restored, and the
    /// returned interval is meant to be scheduled directly as the next
    /// timer delay.
    pub fn tick(&mut self) -> Option<(StepInterval, bool, bool, bool)> {
        let mut step_x = false;
        let mut step_y = false;

        if let Some(takeup) = self.backlash_takeup.as_mut() {
            // Backlash takeup runs before the committed block starts moving.
            // `current_block` stays untouched and `done` stays false, so nothing
            // downstream, including segment-completed events and credit accounting,
            // sees this as part of the block.
            if takeup.steps_x_remaining > 0 {
                step_x = true;
                takeup.steps_x_remaining -= 1;
            }

            if takeup.steps_y_remaining > 0 {
                step_y = true;
                takeup.steps_y_remaining -= 1;
            }

            if takeup.steps_x_remaining == 0 && takeup.steps_y_remaining == 0 {
                self.backlash_takeup = None
            }

            // Fixed cadence, independent of the block's own feedrate.
            // This only removes mechanical slack and is not part of the planned
            // motion.
            const BACKLASH_TAKEUP_INTERVAL_US: u64 = 300;

            let interval = StepInterval {
                micros: BACKLASH_TAKEUP_INTERVAL_US,
            };
            return Some((interval, step_x, step_y, false));
        }

        // SAFETY:
        // `tick` is called only after a block has been committed with
        // `commit_prepared`, which establishes `current_block` before execution.
        let mut block = unsafe { self.current_block.take().unwrap_unchecked() };

        match self.mode {
            PlannerMode::Trapezoidal => {
                // Bresenham line stepping: the major axis steps every
                // tick, the minor axis steps whenever its accumulated
                // error catches up to the major axis's step count. This
                // is what keeps a diagonal move on a straight line
                // without needing a separate timer per axis.
                match block.major_axis {
                    Axis::X => step_x = true,
                    Axis::Y => step_y = true,
                }

                block.error += block.minor_steps;
                if block.error >= block.major_steps {
                    match block.minor_axis {
                        Axis::X => step_x = true,
                        Axis::Y => step_y = true,
                    }

                    block.error -= block.major_steps;
                }

                block.steps_done += 1;

                self.update_step_interval(&block);
            }

            PlannerMode::ConstantVelocity => {
                // Homing: both axes step together at a fixed interval,
                // no acceleration profile involved.
                step_x = true;
                step_y = true;
                block.steps_done += 1;
            }
        };

        let mut done = false;

        if self.mode == PlannerMode::Trapezoidal {
            // If the segment's movement hasn't finished, we keep the block
            // otherwise, it'll remain as None and a new block will be loaded
            if block.steps_done < block.major_steps {
                self.current_block = Some(block);
            } else {
                done = true
            }
        }

        let micros = self.step_interval.to_num::<u64>();
        let interval = StepInterval { micros };

        Some((interval, step_x, step_y, done))
    }

    /// Advances `step_interval` by one iteration of Austin's stepper
    /// acceleration recurrence.
    ///
    /// The recurrence updates the interval incrementally. Each new interval
    /// is derived from the current one and `n`, rather than recomputing it
    /// from scratch with a square root every step. That trade-off, an extra
    /// `i32` and a division per step instead of a square root per step, is
    /// what makes this cheap enough to run inside the ISR on this MCU.
    ///
    /// The recurrence is only exact when `n` counts up from 0 at rest
    /// during acceleration or down to 0 at rest during deceleration. When
    /// used to decelerate toward a nonzero exit speed, it still approaches
    /// that speed but overshoots it during the last few steps as the
    /// `4n+1` denominator shrinks. This is why deceleration is clamped
    /// against `block.exit_step_interval` below rather than trusted to land
    /// exactly on target.
    fn update_step_interval(&mut self, block: &BlockExecution) {
        let two = I24F8::from_num(2);
        let current = self.step_interval;

        if block.steps_done < block.accel_until {
            let denom = I24F8::from_num(4 * self.n + 1);
            let delta = (two * current) / denom;
            self.step_interval = current - delta;
            self.n += 1;

            if self.step_interval < block.cruise_interval {
                self.step_interval = block.cruise_interval;
            }
        } else if block.steps_done >= block.decel_from {
            let n_decel = block.major_steps - block.steps_done + block.exit_n;
            if n_decel >= 1 {
                let denom = I24F8::from_num(4 * n_decel + 1);
                let delta = (two * current) / denom;
                self.step_interval = current + delta;
            }

            // See compute_trapezoid: this is the hard ceiling that keeps
            // the recurrence above from overshooting past the speed the
            // next block is expecting to be entered at.
            if let Some(target) = block.exit_step_interval
                && self.step_interval > target
            {
                self.step_interval = target;
            }
        }

        // Last-resort safety net. Regardless of what produced it, the interval
        // is never allowed to exceed this value. A runaway interval here
        // previously meant the machine could visibly stall for up to a second
        // between steps.
        const MAX_STEP_INTERVAL_US: i64 = 50_000;
        let max = I24F8::from_num(MAX_STEP_INTERVAL_US);
        if self.step_interval > max {
            self.step_interval = max;
        }
    }

    pub fn push_prepared(&mut self, p: PreparedBlock) -> Result<(), Error> {
        self.prepared.enqueue(p)
    }

    pub fn pop_prepared(&mut self) -> Option<PreparedBlock> {
        self.prepared.dequeue()
    }

    pub fn prepared_len(&self) -> usize {
        self.prepared.len()
    }

    pub fn prepared_is_full(&self) -> bool {
        self.prepared.is_full()
    }

    /// Whether a block is currently being stepped through.
    pub fn is_moving(&self) -> bool {
        self.current_block.is_some()
    }

    /// Builds the execution state for `block`, exiting at `exit_speed_sqr`.
    ///
    /// Static rather than a method on `self`: it touches no executor state,
    /// only the machine config, so it can run outside the critical section
    /// that guards the executor's live state. Callers are expected to pass
    /// the result to `commit_prepared` once that state is actually needed.
    pub fn prepare(block: &Block, exit_speed_sqr: f32) -> PreparedBlock {
        let tpm = block.major_steps as f32 / block.millimeters;

        let mut exec = BlockExecution {
            major_steps: block.major_steps as i32,
            minor_steps: block.minor_steps as i32,
            major_axis: block.major_axis,
            minor_axis: block.minor_axis,

            accel_until: 0,
            decel_from: 0,

            exit_n: 0,
            cruise_interval: I24F8::ZERO,

            error: 0,
            steps_done: 0,
            exit_step_interval: None,
        };

        compute_trapezoid(&mut exec, block, exit_speed_sqr, tpm);

        // A block only needs a restart when it begins from a dead stop
        // (entry speed zero). Otherwise, it continues whatever the recurrence
        // is already doing for the block currently executing, so
        // `step_interval` and `n` should be left untouched.
        //
        // t0 = 0.676 * sqrt(2 / accel_steps) is Austin's correction for the
        // very first step of a motor at rest. The plain acceleration equation
        // assumes continuous motion and therefore overestimates the delay
        // needed specifically for step 1. The 0.676 factor comes from that
        // derivation and is not an arbitrary tuning constant.
        let restart = if block.entry_speed_sqr == 0.0 {
            let accel_steps = block.acceleration * tpm;
            let t0_us = 0.676 * libm::sqrtf(2.0 / accel_steps) * 1_000_000.0;
            (I24F8::from_num(t0_us), 1)
        } else {
            let v = libm::sqrtf(block.entry_speed_sqr);
            let c_us = (1_000_000.0 / (v * tpm)).min(50_000.0);
            let n = (block.entry_speed_sqr * tpm / (2.0 * block.acceleration)) as i32;
            (I24F8::from_num(c_us), n.max(1))
        };

        (exec, block.direction.0, block.direction.1, Some(restart))
    }

    /// Makes a previously prepared block the one currently executing.
    ///
    /// This is the only place allowed to update `current_block`,
    /// `step_interval`, and `n` for a new block. Everything computed by
    /// `prepare` ahead of time becomes live here, exactly when the ISR
    /// is ready for it. This is also where a direction change is detected
    /// and, when backlash compensation is configured, queued to run before
    /// this block's actual steps.
    pub fn commit_prepared(
        &mut self,
        exec: BlockExecution,
        x_sign: AxisSign,
        y_sign: AxisSign,
        restart: Option<(I24F8, i32)>,
    ) {
        if let Some((interval, n)) = restart {
            self.step_interval = interval;
            self.n = n;
        }

        if let Some(bl) = self.config.backlash {
            let x_changed = x_sign != self.last_x_dir;
            let y_changed = y_sign != self.last_y_dir;

            let steps_x = if x_changed { bl.x_steps } else { 0 };
            let steps_y = if y_changed { bl.y_steps } else { 0 };

            if steps_x > 0 || steps_y > 0 {
                self.backlash_takeup = Some(BacklashTakeup {
                    steps_x_remaining: steps_x,
                    steps_y_remaining: steps_y,
                });
            }
        }

        self.last_x_dir = x_sign;
        self.last_y_dir = y_sign;
        self.current_block = Some(exec)
    }
}
