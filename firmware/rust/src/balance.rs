//! Motor-only observer. One update per completed millisecond, in TIM2.
use crate::{Fault, balance_coefficients::*};
use core::array::from_fn;

const N: usize = 4; // unit: lower and upper angles and their rates
type State = [f32; N];
type Matrix = [State; N];

pub struct Balance {
    state: State,
    covariance: Matrix,
    iq: f32,
    drag: f32,
    simulation: Option<(State, f32)>,
}

fn dot(a: State, b: State) -> f32 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

impl Balance {
    pub fn new(lower: f32, speed: f32, rehearsal: bool) -> Self {
        Self {
            state: [lower, 0., speed, 0.],
            covariance: PRIOR,
            iq: 0.,
            drag: 0.,
            simulation: rehearsal.then_some(([0., 0.01, 0., 0.], 0.)),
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
        // Only TEST supplies a plant. Exercise a small upper-link release
        // with the same lag and nominal drag, keeping its true tilt private.
        let (lower, measured) = if let Some((x, iq)) = &mut self.simulation {
            *iq += LAG * (previous - *iq);
            let drive = *iq - DRAG * libm::tanhf(x[2] / TRANSITION);
            *x = from_fn(|i| dot(F[i], *x) + U[i] * drive);
            (x[0], *iq)
        } else {
            (lower, measured)
        };
        // Fuse elapsed mean Iq with the current-loop prediction.
        self.iq += LAG * (previous - self.iq);
        self.iq += CORRECTION * (measured - self.iq);
        let predicted: State = from_fn(|i| dot(F[i], self.state) + U[i] * (self.iq - self.drag));

        // H = [1,0,0,0]. Retain symmetry in the scalar covariance downdate.
        let fp: Matrix =
            from_fn(|i| from_fn(|j| (0..N).map(|k| F[i][k] * self.covariance[k][j]).sum()));
        let p: Matrix = from_fn(|i| from_fn(|j| dot(fp[i], F[j]) + Q[i][j]));
        let innovation = p[0][0] + R;
        if !(R..=1.).contains(&innovation) {
            return Err(Fault::Estimate);
        }
        for i in 0..N {
            let gain = p[i][0] / innovation;
            self.state[i] = predicted[i] + gain * (lower - predicted[0]);
            for (j, row) in p.iter().enumerate().take(i + 1) {
                let value = p[i][j] - gain * row[0];
                if !value.is_finite() {
                    return Err(Fault::Estimate);
                }
                self.covariance[i][j] = value;
                self.covariance[j][i] = value;
            }
        }
        if !self.state.iter().all(|v| v.is_finite()) {
            return Err(Fault::Estimate);
        }
        if lower.abs() >= travel || self.state[0].abs() >= travel || self.upper().abs() >= travel {
            return Err(Fault::Capture);
        }
        self.drag = DRAG * libm::tanhf(self.state[2] / TRANSITION);
        Ok(self.drag - dot(K, self.state))
    }
}
