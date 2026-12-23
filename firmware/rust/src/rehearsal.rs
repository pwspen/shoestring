//! Long-duration velocity workload using the gate-off current limits.
use crate::command::Settings;
use crate::{
    COUNTS, Fault, HZ,
    current::{Foc, Output, Sample},
    model::Motor,
    motion::{Feedback, Motion, Window},
    protection::{Exposure, Guard},
};
const MOTOR: Motor = Motor::BENCH;
const SUSTAINED: f32 = Settings::CHECK_MOTION.sustained;

pub fn controller() -> Result<Motion, Fault> {
    Motion::new(MOTOR, Settings::CHECK_MOTION)
}

pub struct Rehearsal {
    foc: Foc,
    guard: Guard,
    heat: Exposure,
    phase: u32,
    window: Window,
}
impl Rehearsal {
    pub fn new() -> Result<Self, Fault> {
        Ok(Self {
            foc: Foc::new(MOTOR, crate::current::Config::SYNTHETIC)?,
            guard: Guard::default(),
            heat: Exposure::default(),
            phase: 0,
            window: Window::new(0)?,
        })
    }
    /// 60 output rpm with centered shunts and nominal 24 V. Keep ADC
    /// conversions and checking on the timed path even under release LTO.
    pub fn current(&mut self, request: f32) -> Result<(u16, Output), Fault> {
        self.phase = (self.phase + 1) % HZ;
        let counts_per_turn = COUNTS as u32 * MOTOR.ratio as u32;
        let acquired = if self.foc.needs_angle() {
            self.phase
        } else {
            (self.phase + HZ - 1) % HZ
        };
        let rotor = ((acquired * counts_per_turn / HZ).wrapping_neg() & (COUNTS as u32 - 1)) as u16;
        let input = core::hint::black_box(Sample {
            b: 2048,
            c: 2048,
            bus: 1567,
            rotor,
        });
        Ok((rotor, self.foc.step(input, request)?))
    }
    pub fn observe(
        &mut self,
        request: f32,
        rotor: u16,
        out: &Output,
    ) -> Result<Option<Feedback>, Fault> {
        self.guard
            .sample(&mut self.heat, SUSTAINED, request, out.current)?;
        self.window.sample(rotor, out, self.heat.fraction())
    }
}
