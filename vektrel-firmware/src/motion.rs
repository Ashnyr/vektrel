use core::cell::RefCell;
use core::sync::atomic::{AtomicBool, Ordering};

use critical_section::CriticalSection;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use emblize::types::Vec2;
use esp_hal::Blocking;
use esp_hal::gpio::Input;
use esp_hal::timer::OneShotTimer;
use vektrel_motion::block::Block;
use vektrel_motion::executor::{MotionExecutor, PreparedBlock};
use vektrel_motion::geometry::AxisSign;
use vektrel_motion::planner::{MotionPlanner, PlanResult};

use crate::config::HOMING_SPEED;
use crate::diagnostics::PLAN_TARGET;
use crate::err_nowait;
use crate::protocol::{Event, MotionCommand, link};
use crate::stepper::StepperMotor;
use crate::tasks::BUSY_OPERATION;

/// Set to stop motion execution immediately. Checked at the top of the ISR.
pub static STOP: AtomicBool = AtomicBool::new(false);

/// Whether the executor is currently running a block or homing.
///
/// Checked before calling `run()` so a new segment doesn't restart
/// execution that's already in progress.
pub static RUNNING: AtomicBool = AtomicBool::new(false);

/// Queue of motion commands waiting to be processed by the motion task.
pub static MOTION_CH: Channel<CriticalSectionRawMutex, (u16, MotionCommand), 32> = Channel::new();

/// Shared motion subsystem, initialized during startup before motion processing begins.
pub static MOTION_SYSTEM: critical_section::Mutex<RefCell<Option<MotionSystem>>> =
    critical_section::Mutex::new(RefCell::new(None));

/// Logical machine state used by command processing.
///
/// Used to resolve motion commands into absolute targets.
/// `pending_barrier` indicates that a barrier is waiting on pending motion.
#[derive(Default)]
pub struct MachineState {
    pub position: Vec2<f32>,
    pub feedrate: u32,

    /// Set by `register_barrier` when a barrier has to wait for earlier motion to
    /// finish, and taken by the ISR when it releases it. Lets the ISR's empty-queue
    /// branch tell "a barrier is waiting on this" apart from "the queue is just
    /// empty" without a channel between the two.
    pub pending_barrier: bool,

    // blocks still queued that come before the barrier
    pub barrier_gate: Option<usize>,
}

/// Owns the firmware-side motion subsystem.
///
/// Combines the machine state, axis controllers, limit inputs, timer,
/// motion planner and executor.
pub struct MotionSystem {
    pub stepper_x: StepperMotor,
    pub stepper_y: StepperMotor,

    pub x_limit: Input<'static>,
    pub y_limit: Input<'static>,
    
    // Previous limit-switch levels used to detect newly triggered limits.
    pub prev_x_lim: bool,
    pub prev_y_lim: bool,

    pub machine: MachineState,

    pub timer: OneShotTimer<'static, Blocking>,

    pub planner: MotionPlanner<33>,
    pub executor: MotionExecutor,
}

/// If the machine is moving, nothing is settled and fewer than this many
/// blocks are prepared, the preparer commits to the current plan instead of waiting.
const MIN_RUNWAY: usize = 2;

impl MotionSystem {
    /// Returns the next settled block ready to be prepared, along with its exit speed.
    ///
    /// Returns `None` when the prepared queue is full or no settled work is available.
    /// If the executor is running low on prepared work and no settled block remains,
    /// the planner is flushed so the current path comes to a safe stop.
    pub fn next_to_prepare(&mut self) -> Option<(Block, f32)> {
        if self.machine.barrier_gate == Some(0) {
            return None;
        }
        
        if self.executor.prepared_is_full() {
            return None;
        }

        // No successor can be prepared in time, so flush the plan to decelerate safely.
        if self.planner.settled_count() == 0
            && self.planner.buffer_len() > 0
            && self.executor.is_moving()
            && self.executor.prepared_len() < MIN_RUNWAY
        {
            self.planner.flush();
        }

        self.planner.peek_settled()
    }

    /// Commits a block the preparer just finished preparing, and starts
    /// execution if the machine was idle with room to run.
    pub fn finish_prepare(&mut self, prepared: PreparedBlock) {
        // Leaving the planner queue is what freezes the block
        self.planner.dequeue_block();
        // Room was checked in `next_to_prepare`; only the ISR can shrink the queue meanwhile.
        self.executor.push_prepared(prepared).ok();

        if let Some(g) = self.machine.barrier_gate.as_mut() {
            *g -= 1;
        }

        self.try_run();
    }

    /// Plans a movement toward the given target at the requested feedrate.
    ///
    /// A `NoOp` result means the target produced no motion block.
    pub fn enqueue_movement(&mut self, v: Vec2<f32>, feedrate: f32) {
        PLAN_TARGET.record(|| {
            match self.planner.plan_target(v, feedrate) {
                Ok(PlanResult::Enqueued) => {}
                Ok(PlanResult::NoOp) => link::try_send(Event::SegmentCompleted),
                Err(_) => {
                    err_nowait!("Target out of bounds");
                    link::try_send(Event::SegmentCompleted);
                },
            };
        });
    }

    /// Closes the path for a barrier, in stream order. Returns true if it must wait.
    pub fn register_barrier(&mut self) -> bool {
        let before = self.planner.buffer_len();
        self.planner.flush();

        let pending = self.executor.is_moving() || self.executor.prepared_len() > 0 || before > 0;
        if pending {
            self.machine.pending_barrier = true;
            self.machine.barrier_gate = Some(before);
        } else {
            // Nothing to wait for: the operation owns the machine from now on.
            BUSY_OPERATION.store(true, Ordering::Relaxed);
        }
        pending
    }

    /// Starts or resumes motion execution.
    ///
    /// The execution timer is scheduled and its interrupt is enabled.
    pub fn run(&mut self) {
        RUNNING.store(true, Ordering::Relaxed);

        // Schedule the first timer event 1 µs ahead rather than at zero, ensuring
        // the interrupt has a non-zero delay before its first invocation.
        self.timer
            .schedule(esp_hal::time::Duration::from_micros(1))
            .ok();
        self.timer.listen();
    }

    /// Starts execution when no operation is in progress and prepared work is available.
    ///
    /// Keeping execution starts centralized here prevents motion from starting
    /// while a barrier operation is still in progress.
    pub fn try_run(&mut self) {
        if !RUNNING.load(Ordering::Relaxed)
            && !BUSY_OPERATION.load(Ordering::Relaxed)
            && self.executor.prepared_len() > 0
        {
            self.run();
        }
    }

    /// Starts the homing procedure for both axes.
    ///
    /// Homing takes control of the motion executor and drives both axes toward
    /// their negative limits.
    pub fn start_homing(&mut self) {
        self.executor.linear_setup(HOMING_SPEED);

        RUNNING.store(true, Ordering::Relaxed);
        self.stepper_x.set_dir(AxisSign::Negative);
        self.stepper_y.set_dir(AxisSign::Negative);
    }
}

/// Provides mutable access to the global [`MotionSystem`].
///
/// The motion system is initialized during system startup before any task or
/// interrupt handler can access it. This initialization is an invariant of the
/// running system.
///
/// # Panics
///
/// Panics if the motion system has not been initialized, indicating a violation
/// of the system initialization invariant.
#[inline]
pub fn with_motion_system<R>(cs: CriticalSection, f: impl FnOnce(&mut MotionSystem) -> R) -> R {
    let mut motion_system_ref = MOTION_SYSTEM.borrow_ref_mut(cs);
    let motion_system = motion_system_ref
        .as_mut()
        .expect("MotionSystem must be initialized before use");

    f(motion_system)
}
