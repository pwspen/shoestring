//! 1 kHz mechanical LADRC. All goals and estimates use output radians and seconds.
use crate::{Fault, MOTION_DT as DT, RAD_PER_COUNT, model::Motor, protection::Release};
use core::f32::consts::TAU;

#[derive(Clone, Copy)]
pub enum Goal {
    Current(f32),
    Velocity(f32),
    Position {
        target: f32,
        travel: f32,
    },
    Indexed(Index),
    Oscillate(crate::oscillation::Cycle),
    Impedance {
        travel: f32,
    },
    Probe,
    Balance {
        zero: i32,
        travel: f32,
        rehearsal: bool,
        learning: Option<crate::learning::Parameters>,
    },
}

/// Absolute phases in a bounded coordinate frame. Move the frame only by
/// whole output turns, keeping the observer and physical displacement intact.
#[derive(Clone, Copy)]
pub struct Index {
    pub(crate) target: f32,
    pub(crate) travel: f32,
    pub(crate) origin: i32,
}

impl Index {
    const RAD: f32 = RAD_PER_COUNT / 8.;
    pub(crate) fn advance(&mut self, position: &mut i32, next: f32) -> Result<(), Fault> {
        if next == self.target {
            return Ok(()); // heartbeat, never reset the travel guard
        }
        if !(next.abs() <= TAU / 2.
            && (self.target - *position as f32 * Self::RAD).abs() <= TAU / 120.)
        {
            return Err(Fault::Command);
        }
        let delta = next - self.target;
        // Only an adjacent quarter turn is legal. Allow float conversion
        // error when phases on opposite sides of the wrap are subtracted.
        let distance = delta.abs().min(TAU - delta.abs());
        if (distance - TAU / 4.).abs() > TAU / 720_000. {
            return Err(Fault::Command);
        }
        let shift = if delta > TAU / 2. {
            131072
        } else if delta < -TAU / 2. {
            -131072
        } else {
            0
        };
        let start = *position + shift;
        if (next - start as f32 * Self::RAD).abs() >= self.travel {
            return Err(Fault::Travel);
        }
        *position = start;
        self.origin = start;
        self.target = next;
        Ok(())
    }

    pub(crate) fn guard(&self, position: i32) -> Result<(), Fault> {
        if (position - self.origin).abs() as f32 * Self::RAD >= self.travel {
            Err(Fault::Travel)
        } else {
            Ok(())
        }
    }
}

/// Output radians, rad/s, A/rad, A·s/rad and A. Caller converts torque
/// units with its own measured or explicitly assumed torque constant.
#[derive(Clone, Copy, Default)]
pub struct Target {
    pub angle: f32,
    pub velocity: f32,
    pub stiffness: f32,
    pub damping: f32,
    pub feed: f32,
}
#[derive(Clone, Copy)]
pub struct Config {
    pub goal: Goal,
    pub peak: f32,
    /// Baseline for excess I²t and its thermal derating.
    pub sustained: f32,
    pub max_speed: f32,
    pub acceleration: f32,
    pub response_ms: u16,
    pub observer_hz: u16,
    /// Explicit output rad/s² per amp. Zero for direct current, impedance and the probe.
    pub gain: f32,
}
#[derive(Default, Clone, Copy)]
pub struct Feedback {
    pub counts: i32,
    pub mean_q: f32,
    pub rail_samples: u8,
    pub heat: f32,
}

impl Feedback {
    /// Signed 9-bit rotor delta and signed sum of twenty mA readings.
    pub fn trace_word(self) -> u32 {
        let sum = libm::roundf(self.mean_q * 20000.) as i32;
        (self.counts as u32 & 511) | ((sum as u32) << 9)
    }
}

pub struct Motion {
    cfg: Config,
    radians: f32,
    balance: Option<crate::balance::Balance>,
    learning: Option<crate::learning::Sweep>,
    wc: f32,
    correction: [f32; 3],
    offset: f32,
    speed: f32,
    disturbance: f32,
    position: i32,
    elapsed: u32,
    velocity: f32,
    request: f32,
    ramp: f32,
    derate: bool,
    flags: u8,
    target: Target,
}
impl Motion {
    // The speed filter follows a constant acceleration seven samples behind.
    const SPEED_WEIGHT: f32 = 0.125;
    const FILTER_LAG: f32 = (1. / Self::SPEED_WEIGHT - 1.) * DT;
    const SLEW: f32 = 0.004; // 4 A/s at 1 kHz
    pub fn new(motor: Motor, cfg: Config) -> Result<Self, Fault> {
        motor.gain()?;
        let b = cfg.gain;
        let max = cfg.max_speed;
        let rpm = TAU / 60.;
        let speed_mode = matches!(cfg.goal, Goal::Velocity(_));
        let valid = match cfg.goal {
            Goal::Balance { travel, .. } => {
                motor.ratio == 8.
                    && b == 0.
                    && cfg.peak <= 1.
                    && (TAU / 3600.0..=TAU / 12.).contains(&travel)
            }
            Goal::Probe => b == 0.,
            Goal::Impedance { travel } => b == 0. && (TAU / 3600.0..=TAU).contains(&travel),
            Goal::Current(a) => b == 0. && a.abs() <= cfg.peak,
            Goal::Velocity(v) => v.abs() <= max,
            Goal::Oscillate(c) => motor.ratio == 8. && c.valid(max, cfg.acceleration),
            Goal::Indexed(i) => {
                motor.ratio == 8.
                    && i.origin == 0
                    && i.target.abs() <= TAU / 2.
                    && (TAU / 3600.0..=TAU).contains(&i.travel)
                    && i.target.abs() < i.travel
            }
            Goal::Position { target, travel } => {
                (TAU / 3600.0..=TAU).contains(&travel) && target.abs() < travel
            }
        };
        if !valid
            || !(0.05..=7.).contains(&cfg.peak)
            || !(0.001..=cfg.peak).contains(&cfg.sustained)
            || !(0.1 * rpm..=TAU).contains(&max)
            || !(0.1 * rpm..=TAU).contains(&cfg.acceleration)
            || !(100..=2000).contains(&cfg.response_ms)
            || !(2..=50).contains(&cfg.observer_hz)
            || (matches!(
                cfg.goal,
                Goal::Velocity(_) | Goal::Position { .. } | Goal::Indexed(_) | Goal::Oscillate(_)
            ) && (!(0.1..=1000.).contains(&b)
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
            learning: match cfg.goal {
                Goal::Balance {
                    zero,
                    learning: Some(params),
                    rehearsal,
                    ..
                } => Some(crate::learning::Sweep::new(
                    zero as f32 * RAD_PER_COUNT / 8.,
                    rehearsal,
                    params,
                )),
                _ => None,
            },
            balance: match cfg.goal {
                Goal::Balance {
                    zero,
                    rehearsal,
                    learning: None,
                    ..
                } => Some(crate::balance::Balance::new(
                    zero as f32 * RAD_PER_COUNT / 8.,
                    rehearsal,
                )),
                _ => None,
            },
            cfg,
            radians: RAD_PER_COUNT / motor.ratio,
            wc,
            correction,
            offset: 0.,
            speed: 0.,
            disturbance: 0.,
            position: if let Goal::Balance { zero, .. } = cfg.goal {
                zero
            } else {
                0
            },
            elapsed: 0,
            velocity: 0.,
            request: 0.,
            ramp: 0.,
            derate: false,
            flags: 0,
            target: Target::default(),
        })
    }
    pub fn set_target(&mut self, t: Target) -> Result<(), Fault> {
        if let Goal::Indexed(ref mut index) = self.cfg.goal {
            return index.advance(&mut self.position, t.angle);
        }
        let Goal::Impedance { travel } = self.cfg.goal else {
            return Err(Fault::Command);
        };
        if !(t.angle.abs() < travel
            && t.velocity.abs() <= self.cfg.max_speed
            && t.feed.abs() <= self.cfg.peak
            && (0.0..=20.).contains(&t.stiffness)
            && (0.0..=2.).contains(&t.damping))
        {
            return Err(Fault::Command);
        }
        self.target = t;
        Ok(())
    }
    pub fn speed(&self) -> f32 {
        self.speed
    }
    pub fn disturbance(&self) -> f32 {
        self.disturbance
    }
    fn observe(&mut self, step: f32, mean: f32) {
        let a = self.disturbance + self.cfg.gain * mean;
        let innovation = step - self.offset - DT * (self.speed + 0.5 * DT * a);
        let [kp, kv, ka] = self.correction;
        self.offset = (kp - 1.) * innovation;
        self.speed += DT * a + kv * innovation;
        self.disturbance += ka * innovation;
    }
    fn velocity_effort(&mut self, target: f32) -> f32 {
        // Advance on the 1 kHz clock, even at rest or on the voltage rail.
        let previous = self.ramp;
        let dv = self.cfg.acceleration * DT;
        self.ramp = target.clamp(previous - dv, previous + dv);
        let error = self.ramp - self.speed;
        let slope = (self.ramp - previous) / DT;
        self.wc * error + if slope * error < 0. { 0. } else { slope }
    }
    // A sudden release can outrun the observer before it unwinds the
    // load estimate. Project one filter lag ahead from encoder speed,
    // discounting one count of quantization. Below two counts/ms the
    // projection cannot reliably distinguish small commanded speeds.
    fn overspeed_limit(&self, speed: f32, goal: f32) -> Option<f32> {
        if speed * self.request <= 0. {
            return None;
        }
        let resolution = self.radians / DT;
        let measured = speed.abs() - resolution;
        let rise = (measured - self.velocity.abs()).max(0.);
        let over = measured + rise - goal.abs().max(2. * resolution);
        if over <= 0. {
            return None;
        }
        // Shed just the current corresponding to the projected overspeed.
        let reduction = over / (Self::FILTER_LAG * self.cfg.gain);
        Some((self.request.abs() - reduction).max(0.))
    }
    /// Return q demand and its maximum change this millisecond, in amps.
    fn demand(
        &mut self,
        input: Feedback,
        step: f32,
        limited: bool,
        cap: f32,
        observed: bool,
    ) -> Result<(f32, f32), Fault> {
        let c = self.cfg;
        let Feedback { counts, mean_q, .. } = input;
        let r = self.request;
        let effort = match c.goal {
            Goal::Balance { travel, .. } => {
                self.position = self.position.checked_add(counts).ok_or(Fault::Travel)?;
                if let Some(sweep) = &mut self.learning {
                    let demand =
                        sweep.step(self.position as f32 * self.radians, self.velocity, travel)?;
                    return Ok((demand, Self::SLEW));
                }
                let demand = self.balance.as_mut().ok_or(Fault::Config)?.step(
                    self.position as f32 * self.radians,
                    mean_q,
                    r,
                    travel,
                )?;
                return Ok((demand, crate::balance_coefficients::SLEW));
            }
            Goal::Probe => return Err(Fault::Command),
            Goal::Impedance { travel } => {
                self.position = self.position.checked_add(counts).ok_or(Fault::Travel)?;
                let angle = self.position as f32 * self.radians;
                if angle.abs() >= travel {
                    return Err(Fault::Travel);
                }
                let t = self.target;
                // Let external loads displace the virtual spring. No disturbance cancellation.
                let amps = t.feed
                    + t.stiffness * (t.angle - angle)
                    + t.damping * (t.velocity - self.velocity);
                return Ok((amps, Self::SLEW));
            }
            Goal::Current(a) => return Ok((a, Self::SLEW)),
            Goal::Velocity(v) => {
                if !observed {
                    self.observe(step, mean_q);
                }
                self.velocity_effort(v)
            }
            Goal::Position { .. } | Goal::Indexed(_) | Goal::Oscillate(_) => {
                self.position = self.position.checked_add(counts).ok_or(Fault::Travel)?;
                let position = self.position as f32 * self.radians;
                let mut velocity = 0.;
                let mut acceleration = 0.;
                let target = match c.goal {
                    Goal::Oscillate(cycle) if position.abs() < cycle.travel => {
                        let [x, v, a] = cycle.reference(self.elapsed);
                        self.elapsed = (self.elapsed + 1) % (cycle.periods[0] + cycle.periods[1]);
                        velocity = v;
                        acceleration = a;
                        x
                    }
                    Goal::Indexed(index) => {
                        index.guard(self.position)?;
                        index.target
                    }
                    Goal::Position { target, travel } if position.abs() < travel => target,
                    _ => return Err(Fault::Travel),
                };
                if !observed {
                    self.observe(step, mean_q);
                }
                let error = target - position - self.offset;
                let approach = (velocity + 0.5 * self.wc * error).clamp(-c.max_speed, c.max_speed);
                acceleration + 2. * self.wc * (approach - self.speed)
            }
        };
        let comp = c.gain * cap;
        let demand = (effort - self.disturbance.clamp(-comp, comp)) / c.gain;
        // The absolute speed limit is independent of the trajectory.
        let excess = if step.abs() > c.max_speed * DT + self.radians {
            step
        } else if self.velocity.abs() >= c.max_speed {
            self.velocity
        } else {
            0.
        };
        if excess * r > 0. || excess * demand > 0. {
            self.flags |= 16;
            let slew = if excess * r > 0. {
                Release::RATE * DT
            } else {
                Self::SLEW
            };
            return Ok((0., slew));
        }

        if let Goal::Velocity(goal) = c.goal
            && let Some(limit) = self.overspeed_limit(step / DT, goal)
        {
            self.flags |= 16;
            // Never use fast slew to increase torque or reverse direction.
            let outward = (demand * r.signum()).clamp(0., limit);
            return Ok((outward.copysign(r), Release::RATE * DT));
        }
        if limited && demand * r > 0. && demand.abs() > r.abs() {
            Ok((r, Self::SLEW))
        } else {
            Ok((demand, Self::SLEW))
        }
    }
    pub fn ramp(&self) -> f32 {
        self.ramp
    }
    pub fn constraints(&self) -> u8 {
        self.flags
    }
    pub fn upper(&self) -> Option<f32> {
        self.learning
            .as_ref()
            .map(|s| s.upper)
            .or_else(|| self.balance.as_ref().map(crate::balance::Balance::upper))
    }
    pub fn step(&mut self, input: Feedback) -> Result<f32, Fault> {
        self.step_with(input, None)
    }
    pub fn step_with(
        &mut self,
        input: Feedback,
        mut experiment: Option<&mut crate::experiment::Experiment>,
    ) -> Result<f32, Fault> {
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
        let speed = step / DT;
        self.velocity += (speed - self.velocity) * Self::SPEED_WEIGHT;
        if self.velocity.abs() > 63. * TAU / 60.
            || (matches!(
                c.goal,
                Goal::Current(_) | Goal::Impedance { .. } | Goal::Balance { .. }
            ) && self.velocity.abs() > c.max_speed)
        {
            return Err(Fault::Speed);
        }
        let r = self.request;
        // Reserve I²t for a 4 A/s ramp back down to the sustained current.
        let delta = (r.abs() + Self::SLEW - c.sustained).max(0.);
        self.derate |= heat + delta * delta * (delta + 3. * c.sustained) / 12. >= 0.8;
        let cap = if self.derate {
            0.9 * c.sustained
        } else {
            c.peak
        };
        let limited = rail_samples >= 10 && mean_q * r > 0. && mean_q.abs() >= 0.25 * r.abs();
        self.flags = (u8::from(limited) << 1) | (u8::from(self.derate) << 3);
        if let Some(lab) = experiment.as_deref_mut() {
            if self.velocity.abs() > c.max_speed {
                return Err(Fault::Speed);
            }
            [self.offset, self.speed, self.disturbance] = lab.observe(counts, mean_q)?;
        }
        let (demand, slew) = self.demand(input, step, limited, cap, experiment.is_some())?;
        if !demand.is_finite() {
            return Err(Fault::Request);
        }
        let capped = demand.clamp(-cap, cap);
        self.request = capped.clamp(r - slew, r + slew);
        self.flags |= u8::from(capped != demand) | (u8::from(self.request != capped) << 5);
        if let Some(lab) = experiment {
            let push = lab.demand(self.velocity);
            if self.flags & (2 | 8 | 16) == 0 && rail_samples == 0 {
                // Limit the controller alone and the sum independently. Only
                // their difference can be attributed to the test stimulus.
                let prev = r - lab.mask();
                let nominal = capped.clamp(prev - slew, prev + slew);
                let total = nominal + push;
                self.request = total.clamp(-cap, cap).clamp(r - slew, r + slew);
                self.flags = (self.flags & !32)
                    | u8::from(total.abs() > cap)
                    | (u8::from(nominal != capped || (total - r).abs() > slew) << 5);
                lab.applied(self.request - nominal);
            } else {
                lab.applied(0.);
            }
        }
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
// Same angular speed bound as 12 counts in one carrier period.
pub const MAX_DELTA: i32 = 12 * crate::FOC_DIV as i32;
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
        if rotor >= crate::COUNTS as u16 || delta.abs() > MAX_DELTA {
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
