//! 1 kHz mechanical LADRC. All goals and estimates use output radians and seconds.
use crate::limits::{self, MAX_A, encoder, milli, motion as m, mrpm_rad_s};
use crate::{
    Fault, MOTION_DT as DT, RAD_PER_COUNT,
    model::Motor,
    physics::{Drag, Load},
    protection::Release,
};
use core::f32::consts::TAU;

/// Output counts, observer gains and the snap geometry assume this gearbox.
pub(crate) const GEAR: f32 = 8.; // unit: GIM8108-8 reduction
pub(crate) const OUTPUT_COUNTS: i32 = crate::COUNTS * GEAR as i32;
const RAIL_SHARE: f32 = 4.; // unit: limited if measured q reaches a quarter of the request

fn positive(x: f32) -> bool {
    x.is_finite() && x > 0.
}

#[derive(Clone, Copy)]
pub enum Goal {
    Current(f32),
    Velocity(f32),
    Position { target: f32, travel: f32 },
    Impedance { travel: f32 },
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
/// The learned load and friction, with every torque as the output current
/// that makes it. The free link stays with the observer.
#[derive(Clone, Copy)]
pub struct Model {
    pub load: Load<f32>,
    pub drag: Drag<f32>,
    pub bias: f32,
    /// Shaft counts from hanging down at the first window.
    pub turned: i32,
}
impl Model {
    pub const NONE: Self = Self::new(0., [0., 0., 1., 0.], 0., 0);

    pub const fn new(gravity: f32, drag: [f32; 4], bias: f32, turned: i32) -> Self {
        let [sliding, low_speed, transition, viscous] = drag;
        Self {
            load: Load {
                inertia: 0.,
                gravity,
                coupling: 0.,
                link_inertia: 0.,
                link_gravity: 0.,
                hinge: 0.,
            },
            drag: Drag {
                sliding,
                low_speed,
                transition,
                viscous,
            },
            bias,
            turned,
        }
    }
    fn valid(&self) -> bool {
        let d = &self.drag;
        positive(d.transition)
            && [self.load.gravity, d.sliding, d.low_speed, d.viscous]
                .iter()
                .all(|x| (0.0..=MAX_A).contains(x))
            && self.bias.abs() <= MAX_A
    }
    /// Current that keeps this speed at this angle from hanging down.
    fn current(&self, angle: f32, speed: f32) -> f32 {
        self.load.weight(angle) + self.drag.torque(speed) + self.bias
    }
}

#[derive(Clone, Copy)]
pub struct Config {
    pub goal: Goal,
    pub peak: f32,
    /// Baseline for excess I²t and its thermal derating.
    pub sustained: f32,
    pub max_speed: f32,
    pub acceleration: f32,
    /// Measured output rad/s at PWM enable. Zero for synthetic tests.
    pub initial_speed: f32,
    pub response_ms: u32,
    pub observer_hz: u32,
    /// Explicit output rad/s² per amp. Zero for direct current and impedance.
    pub gain: f32,
    pub model: Model,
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
    /// Acceleration that neither the current nor the model explains.
    residual: f32,
    /// Counts from hanging down, within a turn.
    turned: i32,
    /// Current from the model in the last request.
    feed: f32,
    /// The model's acceleration, as late as the observer would have found it.
    modeled: [f32; 3],
    pole: f32,
    position: i32,
    velocity: f32,
    request: f32,
    ramp: f32,
    derate: bool,
    flags: u8,
    target: Target,
}
impl Motion {
    // The speed filter follows a constant acceleration seven samples behind.
    const SPEED_WEIGHT: f32 = 0.125; // unit: speed filter weight per millisecond
    const FILTER_LAG: f32 = (1. / Self::SPEED_WEIGHT - 1.) * DT;
    const SLEW: f32 = milli(m::SLEW_MA_PER_MS);
    // fixed: speed over target that the release guard ignores, output mrpm
    // Encoder jitter within 1 ms must not cut the current of a moving arm.
    const SHED_SLACK_MRPM: i32 = 10000;
    pub fn new(motor: Motor, cfg: Config) -> Result<Self, Fault> {
        motor.gain()?;
        let b = cfg.gain;
        let max = cfg.max_speed;
        let speed_mode = matches!(cfg.goal, Goal::Velocity(_));
        let valid = match cfg.goal {
            Goal::Impedance { travel } => b == 0. && positive(travel),
            Goal::Current(a) => b == 0. && a.abs() <= cfg.peak,
            Goal::Velocity(v) => v.abs() <= max,
            Goal::Position { target, travel } => target.abs() < travel,
        };
        // Hardware protections and positive settings. LADRC divides by b0.
        if !valid
            || !cfg.initial_speed.is_finite()
            || cfg.initial_speed.abs() > mrpm_rad_s(m::SPEED_TRIP_MRPM)
            || !(positive(cfg.peak) && cfg.peak <= MAX_A)
            || !(positive(cfg.sustained) && cfg.sustained <= cfg.peak)
            || !positive(max)
            || !positive(cfg.acceleration)
            || cfg.response_ms == 0
            || cfg.observer_hz == 0
            || !cfg.model.valid()
            || (matches!(cfg.goal, Goal::Velocity(_) | Goal::Position { .. }) && !positive(b))
        {
            return Err(Fault::Config);
        }
        let wc = if speed_mode { 3912. } else { 5834. } / cfg.response_ms as f32;
        let p = libm::expf(-TAU * cfg.observer_hz as f32 * DT);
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
            speed: cfg.initial_speed,
            residual: 0.,
            turned: cfg.model.turned,
            feed: 0.,
            modeled: [0.; 3],
            pole: p,
            position: 0,
            velocity: cfg.initial_speed,
            request: 0.,
            ramp: if speed_mode {
                cfg.initial_speed.clamp(-max, max)
            } else {
                0.
            },
            derate: false,
            flags: 0,
            target: Target::default(),
        })
    }
    /// Change the requested reference before the usual feedback and guards.
    pub fn reference(&mut self, value: i32) -> Result<(), Fault> {
        match &mut self.cfg.goal {
            Goal::Current(a) => *a = limits::milli(value),
            Goal::Velocity(v) => *v = limits::mrpm_rad_s(value),
            Goal::Position { target, .. } => *target = limits::mdeg_rad(value),
            Goal::Impedance { .. } => return Err(Fault::Command),
        }
        Ok(())
    }

    pub fn set_target(&mut self, t: Target) -> Result<(), Fault> {
        let Goal::Impedance { travel } = self.cfg.goal else {
            return Err(Fault::Command);
        };
        if !(t.angle.abs() < travel
            && t.velocity.abs() <= self.cfg.max_speed
            && t.feed.abs() <= self.cfg.peak
            && t.stiffness.is_finite()
            && t.damping.is_finite())
        {
            return Err(Fault::Command);
        }
        self.target = t;
        Ok(())
    }
    /// What this mode follows: amps, the ramped rad/s or radians.
    pub fn tracked(&self) -> f32 {
        match self.cfg.goal {
            Goal::Current(amps) => amps,
            Goal::Velocity(_) => self.ramp,
            Goal::Position { target, .. } => target,
            Goal::Impedance { .. } => self.target.angle,
        }
    }
    pub fn speed(&self) -> f32 {
        self.speed
    }
    /// Everything that turns the shaft besides the measured current, with or
    /// without a model.
    pub fn disturbance(&self) -> f32 {
        self.residual + self.modeled[2]
    }
    /// Acceleration that the observer still has to estimate, in rad/s².
    pub fn residual(&self) -> f32 {
        self.residual
    }
    /// Current from the model in the last request.
    pub fn feed(&self) -> f32 {
        self.feed
    }
    /// Look for what the model left out. An exact model leaves nothing.
    fn observe(&mut self, step: f32, mean: f32) {
        let mut value = -self.cfg.gain * self.feed;
        for lag in &mut self.modeled {
            *lag = value + self.pole * (*lag - value);
            value = *lag;
        }
        let a = self.residual + self.cfg.gain * (mean - self.feed);
        let innovation = step - self.offset - DT * (self.speed + 0.5 * DT * a);
        let [kp, kv, ka] = self.correction;
        self.offset = (kp - 1.) * innovation;
        self.speed += DT * a + kv * innovation;
        self.residual += ka * innovation;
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
        let slack = mrpm_rad_s(Self::SHED_SLACK_MRPM);
        let over = measured + rise - goal.abs().max(2. * resolution) - slack;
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
    ) -> Result<(f32, f32), Fault> {
        let c = self.cfg;
        let Feedback { counts, mean_q, .. } = input;
        let r = self.request;
        // The friction of the speed asked for, not of the measured one, whose
        // noise would flip its sign near rest.
        let (effort, speed) = match c.goal {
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
                self.observe(step, mean_q);
                (self.velocity_effort(v), self.ramp)
            }
            Goal::Position { target, travel } => {
                self.position = self.position.checked_add(counts).ok_or(Fault::Travel)?;
                let position = self.position as f32 * self.radians;
                if position.abs() >= travel {
                    return Err(Fault::Travel);
                }
                self.observe(step, mean_q);
                let error = target - position - self.offset;
                let approach = (0.5 * self.wc * error).clamp(-c.max_speed, c.max_speed);
                (2. * self.wc * (approach - self.speed), approach)
            }
        };
        let comp = c.gain * cap;
        self.feed = c.model.current(self.turned as f32 * self.radians, speed);
        // Limit total compensation. Even a model larger than the current
        // limit must be fully cancellable by the residual observer.
        let load = (self.residual - c.gain * self.feed).clamp(-comp, comp);
        let demand = (effort - load) / c.gain;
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
    pub fn step(&mut self, input: Feedback) -> Result<f32, Fault> {
        let Feedback {
            counts,
            mean_q,
            rail_samples,
            heat,
        } = input;
        if !(-MAX_A..=MAX_A).contains(&mean_q)
            || !(0.0..1.).contains(&heat)
            || u32::from(rail_samples) > crate::MOTION_DIV
        {
            return Err(Fault::Request);
        }
        if !limits::within(counts.unsigned_abs(), [0, limits::window_counts() - 1]) {
            return Err(Fault::Speed);
        }
        let c = self.cfg;
        self.turned = (self.turned + counts) % OUTPUT_COUNTS;
        let step = counts as f32 * self.radians;
        let speed = step / DT;
        self.velocity += (speed - self.velocity) * Self::SPEED_WEIGHT;
        if self.velocity.abs() > mrpm_rad_s(m::SPEED_TRIP_MRPM)
            || (matches!(c.goal, Goal::Current(_) | Goal::Impedance { .. })
                && self.velocity.abs() > c.max_speed)
        {
            return Err(Fault::Speed);
        }
        let r = self.request;
        // Reserve I²t for the slew ramp back down to the sustained current.
        let delta = (r.abs() + Self::SLEW - c.sustained).max(0.);
        let reserve = delta * delta * (delta + 3. * c.sustained) / 12.;
        self.derate |= heat + reserve >= milli(m::DERATE_PERMILLE);
        let cap = if self.derate {
            milli(m::DERATED_PERMILLE) * c.sustained
        } else {
            c.peak
        };
        // A window mostly on the voltage rail, still delivering current in
        // the requested direction, holds the request instead of winding up.
        let limited = u32::from(rail_samples) * 2 >= crate::MOTION_DIV
            && mean_q * r > 0.
            && mean_q.abs() >= r.abs() / RAIL_SHARE;
        self.flags = (u8::from(limited) << 1) | (u8::from(self.derate) << 3);
        let (demand, slew) = self.demand(input, step, limited, cap)?;
        if !demand.is_finite() {
            return Err(Fault::Request);
        }
        let capped = demand.clamp(-cap, cap);
        self.request = capped.clamp(r - slew, r + slew);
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
/// Encoder plausibility between angle acquisitions, two carriers apart.
pub const MAX_DELTA: i32 = encoder::MAX_COUNTS_PER_CARRIER * crate::FOC_DIV as i32;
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
        if !(-MAX_A..=MAX_A).contains(&output.current.q) {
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
