//! Finite identification sweep about the hanging equilibrium. The inferred
//! upper angle can stop the sweep but never contributes to drive torque.
use crate::limits::{learn_rate, mdeg_rad, trace};
use crate::protocol::learn;
use crate::{Fault, MOTION_DT as DT, balance_coefficients::*};
use core::f32::consts::TAU;

/// USB integers. Parse in the foreground, never on the carrier.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Parameters {
    pub(crate) duration: i32,
    start: i32,
    end: i32,
    pub(crate) amplitude: i32,
    centering: i32,
    damping: i32,
    fade: i32,
    upper: i32,
    pub(crate) divider: u16,
}

impl Parameters {
    pub(crate) fn parse(ms: i32, fields: &mut core::str::Split<'_, char>) -> Option<Self> {
        let p: [i32; learn::LEN] = crate::command::read(fields)?;
        let (start, end, amplitude, centering) = (
            p[learn::START_FREQUENCY],
            p[learn::END_FREQUENCY],
            p[learn::AMPLITUDE],
            p[learn::CENTERING],
        );
        let (damping, fade, hz, upper) = (
            p[learn::DAMPING],
            p[learn::FADE],
            p[learn::SAMPLE_RATE],
            p[learn::UPPER_STOP],
        );
        // Shape is yours. Only what the sweep and its recording need.
        if ![ms, start, end, fade, upper].iter().all(|&x| x > 0)
            || [amplitude, centering, damping].iter().any(|&x| x < 0)
            || !learn_rate(hz)
            || i64::from(ms) * i64::from(hz) > i64::from(trace::SAMPLES) * 1000
        {
            return None;
        }
        Some(Self {
            duration: ms,
            start,
            end,
            amplitude,
            centering,
            damping,
            fade,
            upper,
            divider: (1000 / hz) as u16,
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
    pub(crate) excitation: Option<f32>,
}

impl Sweep {
    pub fn new(lower: f32, speed: f32, rehearsal: bool, params: Parameters) -> Self {
        Self {
            params,
            ms: 0,
            rehearsal,
            z: COUPLING * lower,
            rate: COUPLING * speed,
            upper: 0.,
            excitation: None,
        }
    }

    pub fn step(&mut self, lower: f32, speed: f32, travel: f32) -> Result<f32, Fault> {
        self.ms += 1;
        let t = self.ms as f32 * DT;
        let x = if self.rehearsal {
            // unit: gate-off rehearsal moves a simulated shaft 0.01 rad at 1 Hz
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
        if x.abs() >= travel || self.upper.abs() >= mdeg_rad(self.params.upper) {
            return Err(Fault::Capture);
        }
        let p = self.params;
        let excitation = self.excitation.take().unwrap_or_else(|| {
            let ms = self.ms as f32;
            let duration = p.duration as f32;
            let hz = (p.start as f32 + 0.5 * (p.end - p.start) as f32 * ms / duration) * 0.001;
            let phase = TAU * t * hz;
            let fade = (ms.min(duration - ms) / p.fade as f32).clamp(0., 1.);
            p.amplitude as f32 * 0.001 * fade * crate::current::Rotation::bounded_sine(phase)
        });
        Ok(excitation - p.centering as f32 * 0.001 * x - p.damping as f32 * 0.001 * speed)
    }
}
