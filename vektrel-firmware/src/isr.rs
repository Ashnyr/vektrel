use crate::diagnostics::UNDERRUN_COUNT;
use crate::motion::MOTION_SYSTEM;
use crate::motion::RUNNING;
use crate::motion::STOP;
use crate::protocol::Event;
use crate::protocol::link;
use crate::tasks::BARRIER_WAKE;
use crate::tasks::BUSY_OPERATION;
use crate::tasks::HOME_DONE;
use crate::tasks::PREPARER_WAKE;
use core::mem;
use core::sync::atomic::Ordering;
use esp_hal::handler;
use esp_hal::time::Duration;
use vektrel_motion::executor::PlannerMode;

// Motion execution interrupt handler.
//
// The handler is intentionally kept on the real-time path. Expensive work
// such as block preparation is normally performed by [`block_preparer_task`],
// with the ISR only falling back to preparation when the next block is not
// ready in time.
#[handler]
pub fn handler() {
    critical_section::with(|cs| {
        let mut motion_system_ref = MOTION_SYSTEM.borrow_ref_mut(cs);

        // SAFETY: MOTION_SYSTEM is initialized during system startup before any
        // task or interrupt handler can access it, and remains initialized for
        // the lifetime of the firmware.
        let motion_system = unsafe { motion_system_ref.as_mut().unwrap_unchecked() };

        // Always clear the interrupt
        motion_system.timer.clear_interrupt();

        if STOP.load(Ordering::Relaxed) {
            return;
        }

        if motion_system.executor.mode != PlannerMode::ConstantVelocity
            && motion_system.executor.current_block.is_none()
        {
            match motion_system.executor.pop_prepared() {
                Some((block, x_dir, y_dir, reset)) => {
                    motion_system.stepper_x.set_dir(x_dir);
                    motion_system.stepper_y.set_dir(y_dir);
                    motion_system
                        .executor
                        .commit_prepared(block, x_dir, y_dir, reset);
                    PREPARER_WAKE.signal(()); // a slot in the prepared queue just freed up
                }
                None => {
                    RUNNING.store(false, Ordering::Relaxed);

                    RUNNING.store(false, Ordering::Relaxed);

                    if motion_system.machine.barrier_gate == Some(0) && mem::take(&mut motion_system.machine.pending_barrier) {
                        motion_system.machine.barrier_gate = None;
                        BUSY_OPERATION.store(true, Ordering::Relaxed);
                        BARRIER_WAKE.signal(());
                        PREPARER_WAKE.signal(());   // the next path may now be prepared during the operation
                    } else if motion_system.planner.settled_count() > 0 {
                        UNDERRUN_COUNT.inc();
                    } else if motion_system.planner.buffer_len() == 0 {
                        link::try_send(Event::PlannerEmpty);
                    }
                    return;
                }
            }
        }

        if let Some((next, sx, sy, done)) = motion_system.executor.tick() {
            let x_lim = motion_system.x_limit.is_low();
            let y_lim = motion_system.y_limit.is_low();
            let x_dir = motion_system.stepper_x.dir().is_positive();
            let y_dir = motion_system.stepper_y.dir().is_positive();

            // Limits only gate motion while homing, during normal drawing a
            // triggered switch must never silently eat a step.
            let can_step_x =
                sx && (motion_system.executor.mode == PlannerMode::Trapezoidal || !x_lim || x_dir);
            let can_step_y =
                sy && (motion_system.executor.mode == PlannerMode::Trapezoidal || !y_lim || y_dir);

            if can_step_x {
                motion_system.stepper_x.step();
            }

            if can_step_y {
                motion_system.stepper_y.step();
            }

            if motion_system.executor.mode == PlannerMode::ConstantVelocity {
                if x_lim && !motion_system.prev_x_lim {
                    // TODO: Add limit-switch debounce to avoid duplicate events caused by
                    //   mechanical switch bounce.
                    link::try_send(Event::XLimitReached);
                    motion_system.planner.position.x = 0.0;
                }

                if y_lim && !motion_system.prev_y_lim {
                    link::try_send(Event::YLimitReached);
                    motion_system.planner.position.y = 0.0;
                }

                // Done once both axes are positioned over their switch while they continue
                // to receive the command to move toward it,  this allows us to
                // distinguish between "just arrived" and "already homed"
                if (x_lim && !x_dir) && (y_lim && !y_dir) {
                    link::try_send(Event::HomeFinished);
                    RUNNING.store(false, Ordering::Relaxed);
                    motion_system.executor.mode = PlannerMode::Trapezoidal;
                    HOME_DONE.signal(());

                    return;
                }
            }

            if done {
                link::try_send(Event::SegmentCompleted);
            }

            motion_system.prev_x_lim = x_lim;
            motion_system.prev_y_lim = y_lim;

            motion_system
                .timer
                .schedule(Duration::from_micros(next.micros))
                .ok();
            motion_system.timer.listen();
        };
    });
}
