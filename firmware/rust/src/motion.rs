//! 1 kHz mechanical LADRC. All goals and estimates use output radians and seconds.
use crate::{Fault, MOTION_DT as DT, RAD_PER_COUNT, model::Motor};
use core::f32::consts::TAU;

#[derive(Clone, Copy)]
pub enum Goal {
    Current(f32),
    Velocity(f32),
    Position { target: f32, travel: f32 },
}
#[derive(Clone, Copy)]
pub struct Config {
    pub goal: Goal,
    pub peak: f32,
    pub hold: f32,
    pub max_speed: f32,
    pub acceleration: f32,
    pub response_ms: u16,
    pub observer_hz: u16,
    /// Explicit output rad/s² per amp. Zero only in torque mode.
    pub gain: f32,
}
#[derive(Default, Clone, Copy)]
pub struct Feedback {
    pub counts: i32,
    pub mean_q: f32,
    pub rail_samples: u8,
    pub heat: f32,
}

pub struct Motion {
    cfg: Config,
    radians: f32,
    wc: f32,
    correction: [f32; 3],
    offset: f32,
    speed: f32,
    disturbance: f32,
    position: i32,
    velocity: f32,
    request: f32,
    ramp: f32,
    progress: i32,
    still: u8,
    derate: bool,
    flags: u8,
}
impl Motion {
    pub fn new(motor: Motor, cfg: Config) -> Result<Self, Fault> {
        motor.gain()?;
        let b = cfg.gain;
        let max = cfg.max_speed;
        let rpm = TAU / 60.;
        let speed_mode = matches!(cfg.goal, Goal::Velocity(_));
        let valid = match cfg.goal {
            Goal::Current(a) => b == 0. && a.abs() <= cfg.peak,
            Goal::Velocity(v) => v.abs() <= max,
            Goal::Position { target, travel } => {
                (TAU / 3600.0..=TAU).contains(&travel) && target.abs() < travel
            }
        };
        if !valid
            || !(0.05..=7.).contains(&cfg.peak)
            || !(0.001..=cfg.peak).contains(&cfg.hold)
            || !(0.1 * rpm..=TAU).contains(&max)
            || !(0.1 * rpm..=TAU).contains(&cfg.acceleration)
            || !(100..=2000).contains(&cfg.response_ms)
            || !(2..=50).contains(&cfg.observer_hz)
            || (!matches!(cfg.goal, Goal::Current(_))
                && (!(0.1..=1000.).contains(&b)
                    || u32::from(cfg.response_ms) * u32::from(cfg.observer_hz)
                        < if speed_mode { 1246 } else { 1858 }))
        {
            return Err(Fault::Config);
        }
        let wc = if speed_mode { 3912. } else { 5834. } / f32::from(cfg.response_ms);
        let p = libm::expf(-TAU * f32::from(cfg.observer_hz) * DT);
        let h = 1. - p;
        let correction = [
            1. - p * p * p,
            1.5 * h * h * (1. + p) / DT,
            h * h * h / (DT * DT),
        ];
        Ok(Self {
            cfg,
            radians: RAD_PER_COUNT / motor.ratio,
            wc,
            correction,
            offset: 0.,
            speed: 0.,
            disturbance: 0.,
            position: 0,
            velocity: 0.,
            request: 0.,
            ramp: 0.,
            progress: 0,
            still: 0,
            derate: false,
            flags: 0,
        })
    }
    pub fn speed(&self) -> f32 {
        self.speed
    }
    pub fn disturbance(&self) -> f32 {
        self.disturbance
    }
    pub fn blocked(&self) -> bool {
        self.still >= 100
    }
    fn observe(&mut self, step: f32, mean: f32) {
        let a = self.disturbance + self.cfg.gain * mean;
        let innovation = step - self.offset - DT * (self.speed + 0.5 * DT * a);
        let [kp, kv, ka] = self.correction;
        self.offset = (kp - 1.) * innovation;
        self.speed += DT * a + kv * innovation;
        self.disturbance += ka * innovation;
    }
    pub fn ramp(&self) -> f32 {
        self.ramp
    }
    pub fn constraints(&self) -> u8 {
        self.flags
    }
    pub fn step(&mut self, input: Feedback) -> Result<f32, Fault> {
        let Feedback {
            counts,
            mean_q,
            rail_samples,
            heat,
        } = input;
        if !(-7.0..=7.).contains(&mean_q) || !(0.0..1.).contains(&heat) || rail_samples > 20 {
            return Err(Fault::Request);
        }
        if counts.unsigned_abs() >= 142 {
            return Err(Fault::Speed);
        }
        let c = self.cfg;
        let step = counts as f32 * self.radians;
        self.velocity += (step / DT - self.velocity) * 0.125;
        if self.velocity.abs() > 63. * TAU / 60.
            || (matches!(c.goal, Goal::Current(_)) && self.velocity.abs() > c.max_speed)
        {
            return Err(Fault::Speed);
        }
        let (trying, speed, error) = match c.goal {
            Goal::Position { target, travel } => {
                self.position = self.position.checked_add(counts).ok_or(Fault::Travel)?;
                let position = self.position as f32 * self.radians;
                if position.abs() >= travel {
                    return Err(Fault::Travel);
                }
                let e = target - position;
                (e.abs() > 4. * self.radians, c.max_speed, e)
            }
            Goal::Velocity(v) => (v != 0., v.abs(), 0.),
            Goal::Current(_) => (false, 0., 0.),
        };
        let r = self.request;
        self.progress += counts;
        let delivered = mean_q * r > 0. && mean_q.abs() > 0.25 * r.abs();
        if !trying || (!delivered && !self.blocked()) || self.progress.abs() >= 4 {
            self.progress = 0;
            self.still = 0;
        } else {
            self.still = self.still.saturating_add(1);
        }
        let blocked = self.blocked();
        // Reserve I²t for a 4 A/s ramp back down to the hold current.
        let delta = (r.abs() + 0.004 - c.hold).max(0.);
        self.derate |= heat + delta * delta * (delta + 3. * c.hold) / 12. >= 0.8;
        let mut cap = if self.derate {
            0.9 * c.hold
        } else if blocked {
            c.hold
        } else {
            c.peak
        };
        if blocked {
            let margin = speed / c.gain;
            cap = cap
                .min(margin * (TAU / 6.) * f32::from(c.observer_hz))
                .min(libm::sqrtf(4. * margin));
        }
        let limited = rail_samples >= 10 && mean_q * r > 0. && mean_q.abs() >= 0.25 * r.abs();
        self.flags =
            (u8::from(limited) << 1) | (u8::from(blocked) << 2) | (u8::from(self.derate) << 3);
        let demand = if let Goal::Current(a) = c.goal {
            a
        } else {
            self.observe(step, mean_q);
            let effort = if let Goal::Velocity(v) = c.goal {
                if blocked {
                    self.ramp = 0.;
                }
                let previous = self.ramp;
                let pause = limited && v * r > 0. && mean_q.abs() < r.abs();
                if !pause && !blocked {
                    let dv = c.acceleration * DT;
                    self.ramp = v.clamp(previous - dv, previous + dv);
                }
                let mut slope = (self.ramp - previous) / DT;
                if slope * (self.ramp - self.speed) < 0. {
                    slope = 0.;
                }
                if blocked {
                    slope = c.acceleration.min(0.5 * cap * c.gain).copysign(v);
                }
                slope + self.wc * (self.ramp - self.speed)
            } else {
                let approach =
                    (0.5 * self.wc * (error - self.offset)).clamp(-c.max_speed, c.max_speed);
                2. * self.wc * (approach - self.speed)
            };
            let comp = c.gain * cap * if blocked { 0.5 } else { 1. };
            let a = (effort - self.disturbance.clamp(-comp, comp)) / c.gain;
            if a * self.velocity > 0. && self.velocity.abs() >= c.max_speed {
                self.flags |= 16;
                0.
            } else if limited && a * r > 0. && a.abs() > r.abs() {
                r
            } else {
                a
            }
        };
        if !demand.is_finite() {
            return Err(Fault::Request);
        }
        let capped = demand.clamp(-cap, cap);
        self.request = capped.clamp(r - 0.004, r + 0.004);
        self.flags |= u8::from(capped != demand) | (u8::from(self.request != capped) << 5);
        Ok(self.request)
    }
}

/// Collect one mechanical observation from twenty actual filtered samples.
/// The encoder direction and wrap are resolved before averaging across ticks.
pub struct Window {
    previous: u16,
    counts: i32,
    sum_ma: i32,
    clipped: u8,
    ticks: u8,
}
impl Window {
    pub fn new(rotor: u16) -> Result<Self, Fault> {
        if rotor >= crate::COUNTS as u16 {
            return Err(Fault::Encoder);
        }
        Ok(Self {
            previous: rotor,
            counts: 0,
            sum_ma: 0,
            clipped: 0,
            ticks: 0,
        })
    }
    pub fn sample(
        &mut self,
        rotor: u16,
        output: &crate::current::Output,
        heat: f32,
    ) -> Result<Option<Feedback>, Fault> {
        let delta = crate::displacement(self.previous, rotor);
        if rotor >= crate::COUNTS as u16 || delta.abs() > 12 {
            return Err(Fault::Encoder);
        }
        if !(-7.0..=7.).contains(&output.current.q) {
            return Err(Fault::Vector);
        }
        self.counts += delta;
        self.previous = rotor;
        self.sum_ma += libm::roundf(output.current.q * 1000.) as i32;
        self.clipped += u8::from(output.q_margin == 0.);
        self.ticks += 1;
        if u32::from(self.ticks) < crate::MOTION_DIV {
            return Ok(None);
        }
        let frame = Feedback {
            counts: self.counts,
            mean_q: self.sum_ma as f32 / (crate::MOTION_DIV as f32 * 1000.),
            rail_samples: self.clipped,
            heat,
        };
        *self = Self::new(rotor)?;
        Ok(Some(frame))
    }
}
