use esp_hal::gpio::OutputPin;
use esp_hal::ledc::Ledc;
use esp_hal::ledc::LowSpeed;
use esp_hal::ledc::channel;
use esp_hal::ledc::timer;
use esp_hal::peripherals::LEDC;
use esp_hal_servo::Servo;
use esp_hal_servo::ServoConfig;
use esp_hal_servo::async_servo::AsyncServo;
use static_cell::StaticCell;

static LEDC_CELL: StaticCell<Ledc<'static>> = StaticCell::new();
static TIMER_CELL: StaticCell<timer::Timer<'static, LowSpeed>> = StaticCell::new();

/// Creates an asynchronous SG90 servo using LEDC.
///
/// The peripheral and timer are stored in static storage because the returned
/// [`AsyncServo`] requires a `'static` lifetime.
pub fn create_servo(
    ledc_peripheral: LEDC<'static>,
    pin: impl OutputPin + 'static,
) -> AsyncServo<'static, LowSpeed, embassy_time::Delay> {
    let config = ServoConfig::sg90(timer::config::Duty::Duty12Bit);

    let ledc = Ledc::new(ledc_peripheral);
    let ledc_ref: &'static mut Ledc<'static> = LEDC_CELL.init(ledc);

    let timer: timer::Timer<'_, LowSpeed> = config
        .configure_timer(
            ledc_ref,
            timer::Number::Timer0,
            timer::LSClockSource::APBClk,
        )
        .expect("failed to configure timer");

    let timer_ref: &'static mut timer::Timer<'static, LowSpeed> = TIMER_CELL.init(timer);

    let blocking_servo = Servo::new(
        "servo Z",
        config.clone(),
        ledc_ref,
        timer_ref,
        channel::Number::Channel0,
        pin,
    )
    .expect("failed to create servo");

    AsyncServo::new(blocking_servo, embassy_time::Delay)
}