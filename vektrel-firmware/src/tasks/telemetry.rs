use core::sync::atomic::{AtomicBool, Ordering};

use embassy_time::{Duration, Ticker};

use crate::{
    motion::with_motion_system,
    protocol::{Event, link},
};

pub static POSITION_REPORTING: AtomicBool = AtomicBool::new(false);

// Position reports are intended for UI updates and monitoring rather than
// motion control. Intervals below 100 ms provide little practical benefit.
const POSITION_REPORT_PERIOD: Duration = Duration::from_millis(250);

#[embassy_executor::task]
pub async fn telemetry_task() {
    let mut ticker = Ticker::every(POSITION_REPORT_PERIOD);

    loop {
        ticker.next().await;

        if !POSITION_REPORTING.load(Ordering::Relaxed) {
            continue;
        }

        // The planner position represents the machine's current logical position.
        let position = critical_section::with(|cs| {
            with_motion_system(cs, |motion_system| motion_system.planner.position)
        });

        link::send(Event::PositionReport(emblize::types::Vec2::new(
            position.x, position.y,
        )))
        .await;
    }
}
