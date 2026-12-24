//! Round trips in output radians. The sign of the first period on the
//! wire selects the waveform. Alternate at zero reference velocity.
use crate::current::Rotation;
use core::f32::consts::TAU;

const QUARTER: f32 = 0.25; // unit: trapezoid legs switch acceleration each quarter period

#[derive(Clone, Copy)]
pub struct Cycle {
    pub(crate) span: f32,
    pub(crate) offset: f32,
    pub(crate) travel: f32,
    pub(crate) start: i32,
    pub(crate) periods: [u32; 2],
    pub(crate) sine: bool,
}

impl Cycle {
    pub(crate) fn valid(self, speed: f32, accel: f32) -> bool {
        let [a, b] = self.periods;
        let t = a.min(b) as f32 * 0.001;
        let span = self.span.abs();
        // The reference must fit your own travel, speed and ramp settings.
        a > 0
            && b > 0
            && span > 0.
            && self.offset.abs() < self.travel
            && (self.offset + self.span).abs() < self.travel
            && span * if self.sine { TAU / 2. } else { 4. } < speed * t
            && span * if self.sine { TAU * TAU / 2. } else { 16. } < accel * t * t
    }

    /// Position, velocity and acceleration feedforward at a millisecond boundary.
    pub fn reference(self, ms: u32) -> [f32; 3] {
        let [a, b] = self.periods;
        let (tick, period) = if ms < a { (ms, a) } else { (ms - a, b) };
        let x = tick as f32 / period as f32;
        let rate = 1000. / period as f32;
        let d = self.span;
        if self.sine {
            let (s, c) = Rotation::pair(TAU * x);
            let w = TAU * rate;
            [
                self.offset + 0.5 * d * (1. - c),
                0.5 * d * w * s,
                0.5 * d * w * w * c,
            ]
        } else {
            // Time from nearest reversal, signed. Switch acceleration
            // halfway through each leg.
            let middle = (QUARTER..1. - QUARTER).contains(&x);
            let u = if middle {
                x - 0.5
            } else if x < QUARTER {
                x
            } else {
                x - 1.
            };
            let k = if middle { -16. * d } else { 16. * d };
            [
                self.offset + (if middle { d } else { 0. }) + 0.5 * k * u * u,
                k * u * rate,
                k * rate * rate,
            ]
        }
    }
}
