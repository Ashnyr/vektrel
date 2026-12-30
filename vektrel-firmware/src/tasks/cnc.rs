use core::sync::atomic::{AtomicBool, Ordering};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::Timer;
use emblize::types::Vec2;
use esp_hal::ledc::LowSpeed;
use esp_hal_servo::async_servo::AsyncServo;
use vektrel_motion::executor::MotionExecutor;

use crate::config::{BASE_FEED_RATE, MOTION_CONFIG, TOOL_DOWN_DEGREES, TOOL_UP_DEGREES};
use crate::info;
use crate::motion::{MOTION_CH, with_motion_system};
use crate::protocol::link;
use crate::protocol::{Ack, MotionCommand};

enum ProgrammingMode {
    Incremental,
    Absolute,
}

struct MotionContext {
    programming_mode: ProgrammingMode,
    feedrate: f32,
}

enum CommandCompletion {
    Immediate,
    Deferred,
}

/// Interprets motion commands and keeps the state needed to resolve them.
///
/// Segments are resolved against the current [`MotionContext`] (programming
/// mode and feedrate) and handed to the motion planner. Barrier commands
/// (tool moves, dwells, homing) are forwarded to [`barrier_task`] instead,
/// so this task keeps receiving and planning segments while they run.
///
/// Commands that complete here are acked here
/// (`CommandCompletion::Immediate`); acks for barrier commands are sent by
/// [`barrier_task`].
/// 
#[embassy_executor::task]
pub async fn cnc_task() {
    use CommandCompletion::{Deferred, Immediate};

    info!("Cnc task init");

    // Some operations, such as homing, must complete before motion can start.
    // schedule_now defers starting the timer until after the command has been
    // acknowledged.
    let mut schedule_now = false;

    let mut context = MotionContext {
        programming_mode: ProgrammingMode::Incremental,
        feedrate: BASE_FEED_RATE,
    };

    loop {
        let (id, cmd) = MOTION_CH.receive().await;

        let completion: CommandCompletion = match cmd {
            MotionCommand::Segment { x, y } => {
                // Resolve the command into an absolute target using the current logical
                // position and the active programming mode.
                let current = critical_section::with(|cs| {
                    with_motion_system(cs, |motion_system| motion_system.planner.position)
                });

                let target: Vec2<f32> = match context.programming_mode {
                    ProgrammingMode::Absolute => Vec2 {
                        x: x.unwrap_or(current.x),
                        y: y.unwrap_or(current.y),
                    },

                    ProgrammingMode::Incremental => Vec2 {
                        x: current.x + x.unwrap_or(0.0),
                        y: current.y + y.unwrap_or(0.0),
                    },
                };

                critical_section::with(|cs| {
                    with_motion_system(cs, |motion_system| {
                        motion_system.enqueue_movement(target, context.feedrate);
                    })
                });

                PREPARER_WAKE.signal(());

                Immediate
            }

            MotionCommand::AbsoluteProgramming => {
                context.programming_mode = ProgrammingMode::Absolute;

                info!("Switched to absolute programming");
                Immediate
            }

            MotionCommand::IncrementalProgramming => {
                context.programming_mode = ProgrammingMode::Incremental;

                info!("Switched to incremental programming");
                Immediate
            }

            MotionCommand::Feedrate(f) => {
                context.feedrate = f as f32;

                info!("Feedrate set to: {}", f);
                Immediate
            }

            // Barrier commands are handled by a separate task so this task can continue
            // accepting and planning subsequent segments while the tool is moving.
            
            MotionCommand::Home => {
                let must_wait = critical_section::with(|cs| with_motion_system(cs, |ms| ms.register_barrier()));
                if must_wait { PREPARER_WAKE.signal(()); }
                BARRIER_CH.send((id, BarrierCommand::Home, must_wait)).await;
                Deferred
            }

            MotionCommand::DwellMillis(millis) => {
                let must_wait = critical_section::with(|cs| with_motion_system(cs, |ms| ms.register_barrier()));
                if must_wait { PREPARER_WAKE.signal(()); }
                BARRIER_CH
                    .send((id, BarrierCommand::DwellMillis(millis), must_wait))
                    .await;
                Deferred
            }

            MotionCommand::ToolUp => {
                let must_wait = critical_section::with(|cs| with_motion_system(cs, |ms| ms.register_barrier()));
                if must_wait { PREPARER_WAKE.signal(()); }
                BARRIER_CH.send((id, BarrierCommand::ToolUp, must_wait)).await;
                Deferred
            }

            MotionCommand::ToolDown => {
                let must_wait = critical_section::with(|cs| with_motion_system(cs, |ms| ms.register_barrier()));
                if must_wait { PREPARER_WAKE.signal(()); }
                BARRIER_CH.send((id, BarrierCommand::ToolDown, must_wait)).await;
                Deferred
            }

            MotionCommand::EndPath => {
                PREPARER_WAKE.signal(());
                critical_section::with(|cs| {
                    with_motion_system(cs, |ms| {
                        ms.planner.flush();
                    })
                });
                Immediate
            }
        };

        if matches!(completion, CommandCompletion::Immediate) {
            link::send(Ack(id)).await;
        }

        // Take and clear the flag so the next command does not inherit the request.
        if core::mem::take(&mut schedule_now) {
            critical_section::with(|cs| {
                with_motion_system(cs, |motion_system| {
                    motion_system.run();
                })
            });
        };
    }
}

enum BarrierCommand {
    Home,
    DwellMillis(u32),
    ToolUp,
    ToolDown,
}

static BARRIER_CH: Channel<CriticalSectionRawMutex, (u16, BarrierCommand, bool), 4> = Channel::new();

/// True while a barrier operation (tool move, dwell, homing) is actually
/// executing. Distinct from `RUNNING`: motion can be enqueued and prepared
/// while this is set, it just cannot start, see `try_run`.
pub static BUSY_OPERATION: AtomicBool = AtomicBool::new(false);

/// Raised by the ISR once execution has drained down to nothing settled,
/// telling a waiting `barrier_task` it's safe to run its operation.
pub static BARRIER_WAKE: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// Raised when homing reaches both limits, since homing has no block to
/// drain, `barrier_task` can't tell it's done the same way it waits on
/// other barriers.
pub static HOME_DONE: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// Runs barrier operations (tool moves, dwells, homing) one at a time,
/// each only after the motion preceding it has actually finished.
///
/// Kept as its own task, separate from `cnc_task`, so segments behind a
/// pending barrier can still be received, planned, and prepared while this
/// waits, see `architecture.md` for why that matters for look-ahead.
/// 
#[embassy_executor::task]
pub async fn barrier_task(mut tool_servo: AsyncServo<'static, LowSpeed, embassy_time::Delay>) {
    tool_servo.set_angle(TOOL_UP_DEGREES).await;

    loop {
        let (id, cmd, must_wait) = BARRIER_CH.receive().await;

        if must_wait {
            BARRIER_WAKE.wait().await;
        }

        match cmd {
            BarrierCommand::Home => {
                critical_section::with(|cs| {
                    with_motion_system(cs, |ms| {
                        ms.start_homing();
                        ms.run();
                    })
                });
                link::send(Ack(id)).await;
                HOME_DONE.wait().await;
            }
            BarrierCommand::DwellMillis(millis) => {
                Timer::after_millis(millis as u64).await;
                link::send(Ack(id)).await;
            }
            BarrierCommand::ToolUp => {
                tool_servo.set_angle(TOOL_UP_DEGREES).await;
                link::send(Ack(id)).await;
            }
            BarrierCommand::ToolDown => {
                tool_servo.set_angle(TOOL_DOWN_DEGREES).await;
                link::send(Ack(id)).await;
            }
        };

        BUSY_OPERATION.store(false, Ordering::Relaxed);
        critical_section::with(|cs| with_motion_system(cs, |ms| {
            PREPARER_WAKE.signal(());
            ms.try_run();
        }));
    }
}

// Signals the block preparer when newly planned motion may require the
// prepared block to be updated.
pub static PREPARER_WAKE: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// Keeps the prepared queue topped up ahead of the ISR, one block at a
/// time, until there's nothing settled left to prepare or no room to put it.
/// 
#[embassy_executor::task]
pub async fn block_preparer_task() {
    loop {
        PREPARER_WAKE.wait().await;

        loop {
            let job =
                critical_section::with(|cs| with_motion_system(cs, |ms| ms.next_to_prepare()));
            let Some((block, exit_speed_sqr)) = job else {
                break;
            };

            let prepared = MotionExecutor::prepare(&MOTION_CONFIG, &block, exit_speed_sqr);

            critical_section::with(|cs| with_motion_system(cs, |ms| ms.finish_prepare(prepared)));
            embassy_futures::yield_now().await;
        }
    }
}
