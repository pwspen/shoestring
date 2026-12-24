//! Independent measured-current supervision at 20 kHz. Inputs in amperes.
use crate::limits::{MAX_A, MAX_A2, milli, protection as p, run};
use crate::{Fault, current::Dq};

fn ma(amps: f32) -> i32 {
    (amps * 1000.) as i32
}

#[derive(Default)]
pub struct Exposure {
    used: u32,
    excess: i32,
    samples: u8,
}
impl Exposure {
    const BUDGET: u32 = p::EXPOSURE_BUDGET as u32;
    // Accumulate in blocks so the per-carrier excess stays within i32.
    const BLOCK: u8 = 20; // unit: carriers summed before updating the budget
    pub fn fraction(&self) -> f32 {
        self.used as f32 / Self::BUDGET as f32
    }
    /// Only credit cooling with gates disabled. Preserve across runs.
    pub fn idle(&mut self) {
        self.used = self
            .used
            .saturating_sub(Self::BUDGET / p::EXPOSURE_COOL_SAMPLES as u32);
    }
    fn sample(&mut self, q: i32, d: i32, sustained: i32) -> Result<(), Fault> {
        self.excess += q * q + d * d - sustained * sustained;
        self.samples += 1;
        if self.samples == Self::BLOCK {
            self.used = self
                .used
                .saturating_add((self.excess.max(0) as u32).div_ceil(u32::from(Self::BLOCK)));
            self.excess = 0;
            self.samples = 0;
        }
        if self.used >= Self::BUDGET {
            Err(Fault::Exposure)
        } else {
            Ok(())
        }
    }
}

/// Per-run counters. A fault ends the run.
#[derive(Default)]
pub struct Guard {
    d_age: u16,
    q_age: u16,
    sign: i32,
    response: i32,
    age: u16,
}
fn persistent(age: &mut u16, bad: bool) -> bool {
    *age = if bad { age.saturating_add(1) } else { 0 };
    i32::from(*age) >= p::PERSIST_SAMPLES
}
fn measured(i: Dq) -> Result<(i32, i32), Fault> {
    if !(0.0..MAX_A2).contains(&(i.q * i.q + i.d * i.d)) {
        return Err(Fault::Vector);
    }
    Ok((
        libm::roundf(i.q * 1000.) as i32,
        libm::roundf(i.d * 1000.) as i32,
    ))
}
impl Guard {
    pub fn sample(
        &mut self,
        heat: &mut Exposure,
        sustained: f32,
        request: f32,
        i: Dq,
    ) -> Result<(), Fault> {
        if !(milli(run::SUSTAINED_MA[0])..=MAX_A).contains(&sustained)
            || !(-MAX_A..=MAX_A).contains(&request)
        {
            return Err(Fault::Request);
        }
        let (q, d) = measured(i)?;
        heat.sample(q, d, ma(sustained))?;
        let r = ma(request);
        if persistent(&mut self.d_age, d.abs() > p::TRACK_D_MA) {
            return Err(Fault::TrackD);
        }
        let excess = q > r.max(0) + p::EXCESS_Q_MA || q < r.min(0) - p::EXCESS_Q_MA;
        if persistent(&mut self.q_age, excess) {
            return Err(Fault::ExcessQ);
        }
        let sign = if r.abs() >= p::RESPONSE_MIN_MA {
            r.signum()
        } else {
            0
        };
        if sign != self.sign {
            self.sign = sign;
            self.age = 0;
            self.response = 0;
        }
        if sign != 0 {
            self.response += p::RESPONSE_RATIO * sign * q - r.abs();
            self.age += 1;
            if i32::from(self.age) == p::PERSIST_SAMPLES {
                self.age = 0;
                if core::mem::take(&mut self.response) < 0 {
                    return Err(Fault::Response);
                }
            }
        }
        Ok(())
    }
}

#[derive(Debug, PartialEq)]
pub enum Stop {
    Ramp(f32),
    Off,
    OffWithNoise,
}
#[derive(Default)]
pub struct Release {
    age: u16,
    quiet: u16,
    tail_squares: u32,
    tail_nonzero: bool,
}
impl Release {
    pub(crate) const RATE: f32 = p::RELEASE_A_PER_S as f32;
    pub fn next(request: f32) -> f32 {
        let step = Self::RATE * crate::DT;
        request - request.clamp(-step, step)
    }
    /// Call once per current sample from release until Off or a latched fault.
    pub fn sample(&mut self, request: f32, i: Dq) -> Result<Stop, Fault> {
        if !(-MAX_A..=MAX_A).contains(&request) {
            return Err(Fault::Request);
        }
        let (q, d) = measured(i)?;
        self.age = self.age.saturating_add(1);
        let age = i32::from(self.age);
        let next = Self::next(request);
        if next == 0. && q.abs() + d.abs() < p::RELEASE_QUIET_MA {
            self.quiet += 1;
        } else {
            self.quiet = 0;
        }
        if i32::from(self.quiet) >= p::RELEASE_QUIET_SAMPLES {
            return Ok(Stop::Off);
        }
        if age > p::RELEASE_SAMPLES - p::RELEASE_TAIL_SAMPLES {
            self.tail_nonzero |= next != 0.;
            self.tail_squares = self.tail_squares.saturating_add((q * q + d * d) as u32);
        }
        if age < p::RELEASE_SAMPLES {
            return Ok(Stop::Ramp(next));
        }
        let quiet = p::RELEASE_QUIET_MA as u32;
        if self.tail_nonzero || self.tail_squares >= p::RELEASE_TAIL_SAMPLES as u32 * quiet * quiet
        {
            return Err(Fault::Decay);
        }
        Ok(Stop::OffWithNoise)
    }
}
