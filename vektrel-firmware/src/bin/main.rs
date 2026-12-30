// vektrel-firmware
//
// Firmware for a two-axis pen-plotter CNC running on an ESP32, built on
// esp-hal and embassy. Talks to a host application over UART using a
// small framed binary protocol (see `protocol`), receiving G-code-derived
// motion commands and streaming back acks, events, and telemetry.
//
// Motion planning and step timing live in the `vektrel-motion` crate,
// this binary is the machine-specific layer around it: peripheral setup,
// the ISR that drives the stepper timer, and the tasks that move commands
// from the wire to the motion system and back.

#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

use embassy_executor::Spawner;
use esp_hal::clock::CpuClock;
use esp_hal::gpio::Input;
use esp_hal::gpio::InputConfig;
use esp_hal::gpio::Pull;
use esp_hal::gpio::{Level, Output, OutputConfig};
use esp_hal::timer::OneShotTimer;
use esp_hal::timer::timg::TimerGroup;
use esp_hal::uart::{Config, Uart};
use firmware_rs::config::MOTION_CONFIG;
use firmware_rs::info;
use firmware_rs::isr::handler;
use firmware_rs::logger::panic::PanicUart;
use firmware_rs::motion::MOTION_SYSTEM;
use firmware_rs::motion::MachineState;
use firmware_rs::motion::MotionSystem;
use firmware_rs::servo::create_servo;
use firmware_rs::stepper::StepperMotor;
use firmware_rs::tasks::*;
use vektrel_motion::executor::MotionExecutor;
use vektrel_motion::planner::MotionPlanner;

#[panic_handler]
fn panic(i: &core::panic::PanicInfo) -> ! {
    use core::fmt::Write;

    let mut uart = PanicUart::new();
    let _ = write!(uart, "{}", i);

    uart.send_frame();

    loop {}
}

esp_bootloader_esp_idf::esp_app_desc!();
#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    info!("Initialized!");

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0);

    // -----------------------------------------------------------------------------
    // UART initialization
    // -----------------------------------------------------------------------------

    let uart0 = Uart::new(peripherals.UART0, Config::default().with_baudrate(115200))
        .unwrap()
        .with_tx(peripherals.GPIO1)
        .with_rx(peripherals.GPIO3)
        .into_async();

    let (rx, tx) = uart0.split();

    // -----------------------------------------------------------------------------
    // Motion system peripherals
    // -----------------------------------------------------------------------------

    let stepper_x = StepperMotor::new(
        Output::new(peripherals.GPIO32, Level::Low, OutputConfig::default()),
        Output::new(peripherals.GPIO33, Level::Low, OutputConfig::default()),
        true,
    );
    let stepper_y = StepperMotor::new(
        Output::new(peripherals.GPIO25, Level::Low, OutputConfig::default()),
        Output::new(peripherals.GPIO26, Level::Low, OutputConfig::default()),
        false,
    );

    // Min limits.
    let x_limit = Input::new(
        peripherals.GPIO13,
        InputConfig::default().with_pull(Pull::Up),
    );
    let y_limit = Input::new(
        peripherals.GPIO14,
        InputConfig::default().with_pull(Pull::Up),
    );

    let tool_servo = create_servo(peripherals.LEDC, peripherals.GPIO27);

    let mut timer = OneShotTimer::new(timg0.timer1);
    timer.set_interrupt_handler(handler);

    let planner = MotionPlanner::new(MOTION_CONFIG);
    let executor = MotionExecutor::new(MOTION_CONFIG);

    critical_section::with(|cs| {
        *MOTION_SYSTEM.borrow_ref_mut(cs) = Some(MotionSystem {
            stepper_x,
            stepper_y,
            x_limit,
            y_limit,
            prev_x_lim: false,
            prev_y_lim: false,
            machine: MachineState::default(),
            timer,
            planner,
            executor,
        })
    });

    // -----------------------------------------------------------------------------
    // Tasks
    // -----------------------------------------------------------------------------

    spawner.must_spawn(cnc_task());
    spawner.must_spawn(barrier_task(tool_servo));
    spawner.must_spawn(command_task(rx));
    spawner.must_spawn(message_task(tx));
    spawner.must_spawn(telemetry_task());
    spawner.must_spawn(block_preparer_task());

    // Never returns.
    match core::future::pending::<core::convert::Infallible>().await {}
}
