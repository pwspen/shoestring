//! Finite identification sweep about the hanging equilibrium. The inferred
//! upper angle can stop the sweep but never contributes to drive torque.
use crate::{Fault, MOTION_DT as DT, balance_coefficients::*};
use core::f32::consts::TAU;

pub struct Sweep {
    ms: u32,
    rehearsal: bool,
    z: f32,
    rate: f32,
    pub upper: f32,
}

impl Sweep {
    pub fn new(lower: f32, rehearsal: bool) -> Self {
        Self {
            ms: 0,
            rehearsal,
            z: COUPLING * lower,
            rate: 0.,
            upper: 0.,
        }
    }

    pub fn step(&mut self, lower: f32, speed: f32, travel: f32) -> Result<f32, Fault> {
        self.ms += 1;
        let t = self.ms as f32 * DT;
        let x = if self.rehearsal {
            0.01 * crate::current::Rotation::bounded_sine(TAU * t)
        } else {
            lower
        };
        // z = upper + (M12/M22) lower removes the noisy base acceleration
        // from the linearized passive hinge equation at hanging rest.
        self.rate -= DT * FREQUENCY_SQ * self.upper;
        self.z += DT * self.rate;
        self.upper = self.z - COUPLING * x;
        if !self.upper.is_finite() {
            return Err(Fault::Estimate);
        }
        if x.abs() >= travel || self.upper.abs() >= TAU / 12. {
            return Err(Fault::Capture);
        }
        let phase = TAU * t * (START_HZ + (END_HZ - START_HZ) * t / 8.);
        let fade = (t.min(4. - t) * 4.).clamp(0., 1.);
        Ok(
            AMPLITUDE * fade * crate::current::Rotation::bounded_sine(phase)
                - CENTERING * x
                - DAMPING * speed,
        )
    }
}
