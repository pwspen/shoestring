//! Hanging start, scheduled tracking, then upright LQR. Angles stay unwrapped
//! from down, including through the handoff. Only the base encoder is sensed.
use crate::current::Rotation;
use crate::{Fault, MOTION_DT, balance_coefficients::*};
use core::array::from_fn;

type State = [f32; 4]; // unit: two absolute angles and their rates

fn advance([x, y, w, z]: State, iq: f32) -> State {
    let [a, b, d, g, h] = MECHANICS;
    let (sin, cos) = Rotation::pair(x - y);
    let c = b * cos;
    let s = b * sin;
    let r = NM_A * (iq - DRAG * libm::tanhf(w / TRANSITION))
        - g * Rotation::bounded_sine(x)
        - s * z * z;
    let t = s * w * w - h * Rotation::bounded_sine(y);
    let dt = MOTION_DT / (a * d - c * c);
    let w = w + dt * (d * r - c * t);
    let z = z + dt * (a * t - c * r);
    [x + MOTION_DT * w, y + MOTION_DT * z, w, z]
}

// unit: schedule columns are state[4], feedforward, K[4], observer[4]
const OBSERVER: usize = 9;

fn sample(ms: usize, col: usize) -> f32 {
    let i = ms / STRIDE;
    let weight = (ms % STRIDE) as f32 / STRIDE as f32;
    let (start, end) = if ms < SWING_MS {
        (PATH[i][col], PATH[i + 1][col])
    } else if col >= OBSERVER {
        let j = i - SWING_MS / STRIDE;
        let gain = col - OBSERVER;
        (
            HOLD_OBSERVER[j][gain],
            HOLD_OBSERVER[(j + 1).min(HOLD_OBSERVER.len() - 1)][gain],
        )
    } else {
        return SCALE[col] * PATH[PATH.len() - 1][col] as f32;
    };
    SCALE[col] * (start as f32 + weight * (end as f32 - start as f32))
}

/// Independent carrier-rate check against the measured base angle.
pub fn reference(ms: usize) -> f32 {
    sample(ms.min(RUN_MS), 0)
}

struct Plant {
    state: State,
    iq: f32,
    request: f32,
}

pub struct Balance {
    state: State,
    iq: f32,
    ms: usize,
    simulation: Option<Plant>,
}

impl Balance {
    pub fn new(lower: f32, speed: f32, rehearsal: bool) -> Self {
        Self {
            state: [lower, 0., speed, 0.],
            iq: 0.,
            ms: 0,
            simulation: rehearsal.then_some(Plant {
                state: [0.; 4],
                iq: 0.,
                request: 0.,
            }),
        }
    }

    pub fn upper(&self) -> f32 {
        self.state[1]
    }

    pub fn step(
        &mut self,
        lower: f32,
        measured: f32,
        previous: f32,
        travel: f32,
    ) -> Result<f32, Fault> {
        self.ms = (self.ms + 1).min(RUN_MS);
        let ms = self.ms;
        // Keep the synthetic plant's full current separate from the small
        // gate-off PWM workload. Quantize its encoder like the bench.
        let (lower, measured, previous) = if let Some(p) = &mut self.simulation {
            p.iq += LAG * (p.request - p.iq);
            p.state = advance(p.state, p.iq);
            let step = crate::RAD_PER_COUNT / crate::model::Motor::BENCH.ratio;
            (libm::roundf(p.state[0] / step) * step, p.iq, p.request)
        } else {
            (lower, measured, previous)
        };
        self.iq += LAG * (previous - self.iq);
        self.iq += CORRECTION * (measured - self.iq);
        let predicted = advance(self.state, self.iq);
        let innovation = lower - predicted[0];
        const FEED: usize = 4; // unit: state width
        self.state = from_fn(|i| predicted[i] + sample(ms, OBSERVER + i) * innovation);
        if !self.state.iter().all(|v| v.is_finite()) {
            return Err(Fault::Estimate);
        }
        let error: State = from_fn(|i| self.state[i] - sample(ms, i));
        // A synthetic miss is advisory. Rehearsal still exercises the full
        // controller and timing checks. RUN always uses the live guards.
        if self.simulation.is_none() {
            if (lower - reference(ms)).abs() >= travel
                || error[0].abs() >= travel
                || error[1].abs() >= travel
            {
                return Err(Fault::Capture);
            }
            if ms == SWING_MS
                && (error[..2].iter().any(|x| x.abs() > CATCH_ANGLE)
                    || error[2..].iter().any(|x| x.abs() > CATCH_RATE))
            {
                return Err(Fault::Capture);
            }
        }
        let demand = if ms < SWING_MS {
            sample(ms, FEED)
                - error
                    .iter()
                    .enumerate()
                    .map(|(i, x)| sample(ms, FEED + 1 + i) * x)
                    .sum::<f32>()
        } else {
            DRAG * libm::tanhf(self.state[2] / TRANSITION)
                - error.iter().zip(K).map(|(x, k)| x * k).sum::<f32>()
        };
        if let Some(p) = &mut self.simulation {
            p.request = demand
                .clamp(-PEAK, PEAK)
                .clamp(previous - SLEW, previous + SLEW);
        }
        Ok(demand)
    }
}
