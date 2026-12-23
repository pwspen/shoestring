//! Finite identification sweep about the hanging equilibrium. The inferred
//! upper angle can stop the sweep but never contributes to drive torque.
use crate::{Fault, MOTION_DT as DT, balance_coefficients::*};
use core::f32::consts::TAU;

/// USB integers. Parse in the foreground, never on the carrier.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Parameters {
    duration: u16,
    start: u16,
    end: u16,
    pub(crate) amplitude: u16,
    centering: u16,
    damping: u16,
    fade: u16,
    pub(crate) divider: u16,
}

impl Parameters {
    pub(crate) fn parse(ms: i32, fields: &mut core::str::Split<'_, char>) -> Option<Self> {
        let mut next = || fields.next()?.parse::<u16>().ok();
        let (start, end, amplitude, centering, damping, fade, hz) = (
            next()?,
            next()?,
            next()?,
            next()?,
            next()?,
            next()?,
            next()?,
        );
        if !(2000..=40000).contains(&ms)
            || ms % 100 != 0
            || start < 100
            || start >= end
            || end > 4000
            || !(1..=180).contains(&amplitude)
            || !(1..=3000).contains(&centering)
            || !(1..=400).contains(&damping)
            || fade < 50
            || i32::from(fade) * 2 > ms
            || !matches!(hz, 100 | 200 | 250 | 500 | 1000)
            || ms * i32::from(hz) > 4096000
        {
            return None;
        }
        Some(Self {
            duration: ms as u16,
            start,
            end,
            amplitude,
            centering,
            damping,
            fade,
            divider: 1000 / hz,
        })
    }
}

/// Keep the feedback loop at 1 kHz. Each stored sample contains the total
/// displacement (signed 12 bits) and interval mean current in 50 µA units.
#[derive(Default)]
pub struct Recorder {
    counts: i32,
    iq: f32,
    samples: u16,
}
impl Recorder {
    pub fn push(&mut self, frame: crate::motion::Feedback, divider: u16) -> Option<u32> {
        self.counts += frame.counts;
        self.iq += frame.mean_q;
        self.samples += 1;
        if self.samples < divider {
            return None;
        }
        let q = libm::roundf(self.iq * (20000. / f32::from(divider))) as i32;
        let word = (self.counts as u32 & 4095) | ((q as u32) << 12);
        *self = Self::default();
        Some(word)
    }
}

pub struct Sweep {
    params: Parameters,
    ms: u32,
    rehearsal: bool,
    z: f32,
    rate: f32,
    pub upper: f32,
}

impl Sweep {
    pub fn new(lower: f32, rehearsal: bool, params: Parameters) -> Self {
        Self {
            params,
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
        let p = self.params;
        let ms = self.ms as f32;
        let duration = f32::from(p.duration);
        let hz = (f32::from(p.start) + 0.5 * f32::from(p.end - p.start) * ms / duration) * 0.001;
        let phase = TAU * t * hz;
        let fade = (ms.min(duration - ms) / f32::from(p.fade)).clamp(0., 1.);
        Ok(
            f32::from(p.amplitude) * 0.001 * fade * crate::current::Rotation::bounded_sine(phase)
                - f32::from(p.centering) * 0.001 * x
                - f32::from(p.damping) * 0.001 * speed,
        )
    }
}
