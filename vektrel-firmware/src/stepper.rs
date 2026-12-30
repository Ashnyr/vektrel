use esp_hal::{
    delay,
    gpio::{Level, Output},
    time::Duration,
};
use vektrel_motion::geometry::AxisSign;

/// Controls a stepper motor through `DIR` and `STEP` signals.
///
/// The controller generates a 2 µs `STEP` pulse and maintains the logical
/// direction independently from the electrical `DIR` level. The output
/// direction can be inverted for motors wired with opposite polarity.
///
/// Designed around the timing requirements of the DRV8825 and compatible with
/// other stepper drivers using a standard `STEP`/`DIR` interface.
pub struct StepperMotor {
    dir: Output<'static>,
    step: Output<'static>,
    is_inverted: bool,
    direction: AxisSign,
}

impl StepperMotor {
    /// Creates a new stepper motor controller.
    pub fn new(dir: Output<'static>, step: Output<'static>, is_inverted: bool) -> Self {
        Self {
            dir,
            step,
            is_inverted,
            direction: AxisSign::default(),
        }
    }

    /// Returns the current logical direction.
    pub fn dir(&self) -> AxisSign {
        self.direction
    }

    /// Sets the motor direction.
    ///
    /// If `is_inverted` is enabled, the output level is inverted.
    pub fn set_dir(&mut self, sign: AxisSign) {
        self.direction = sign;
        let sign = if self.is_inverted { !sign } else { sign };

        let level = match sign {
            AxisSign::Positive => Level::High,
            AxisSign::Negative => Level::Low,
        };

        self.dir.set_level(level);
    }

    /// Generates a single 2 µs `STEP` pulse.
    #[inline]
    pub fn step(&mut self) {
        self.step.set_high();
        delay::Delay::new().delay(Duration::from_micros(2));
        self.step.set_low();
    }
}
