//! Repeatable profiling workload. No dependence on sensor or power state.
use crate::{
    COUNTS, Fault, HZ,
    current::{Config, Foc, Output, Sample},
    model::Motor,
    motion::{self, Feedback, Goal, Motion, Window},
    protection::{Exposure, Guard},
};
use core::f32::consts::TAU;
const MOTOR: Motor = Motor::BENCH;
const HOLD: f32 = 0.1;

pub fn controller() -> Result<Motion, Fault> {
    Motion::new(
        MOTOR,
        motion::Config {
            goal: Goal::Velocity(TAU),
            peak: Config::SYNTHETIC.peak,
            hold: HOLD,
            max_speed: TAU,
            acceleration: TAU,
            response_ms: 500,
            observer_hz: 10,
            gain: MOTOR.gain()?,
        },
    )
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
            foc: Foc::new(MOTOR, Config::SYNTHETIC)?,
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
        let rotor =
            ((self.phase * counts_per_turn / HZ).wrapping_neg() & (COUNTS as u32 - 1)) as u16;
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
            .sample(&mut self.heat, HOLD, request, out.current)?;
        self.window.sample(rotor, out, self.heat.fraction())
    }
}
