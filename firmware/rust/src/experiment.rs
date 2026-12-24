//! Opt-in 1 kHz bench comparison. All estimates use rotor counts and ms.
//! Only an accepted, limited current increment is masked from the observers.
use crate::limits::{session, ticks_per_ms};
use crate::protocol::lab;
use crate::{Fault, RAD_PER_COUNT, motion::Config};
use core::f32::consts::TAU;

const RAD: f32 = RAD_PER_COUNT / crate::motion::GEAR;
// Estimators 0 to 2 use fixed gains. 3 and 4 evolve and 4 also adapts.
const EVOLVING: usize = 3; // unit: estimator index
const ADAPTIVE: usize = 4; // unit: estimator index
const SETTLE_STEPS: usize = 2048; // unit: iterations to converge the steady Kalman gain
const ESTIMATORS: u32 = 5; // unit: two fixed ESOs, the steady KF, the KF and the adaptive KF
const KINDS: u8 = 5; // unit: pulse, step, sweep, random and doublet disturbances
/// A disturbance input must be renewed as often as any other command.
const STALE: u32 = session::COMMAND_AGE_TICKS as u32 / ticks_per_ms();
const RPM: f32 = RAD * 60000. / TAU;

#[derive(Clone, Copy, Default)]
pub struct Input {
    id: u32,
    kind: u8,
    ma: i32,
}
impl Input {
    pub fn new(id: u32, kind: u8, ma: i32) -> Option<Self> {
        // The run's sustained current bounds the amplitude in update.
        (kind <= KINDS && (kind != 0 || ma == 0) && (id != 0 || kind == 0)).then_some(Self {
            id,
            kind,
            ma,
        })
    }
}

// Symmetric posterior [pp, pv, pa, vv, va, aa]. Acceleration random walk.
#[derive(Clone, Copy)]
struct Cov([f32; 6]);
impl Cov {
    fn advance(&mut self, q: f32, r: f32) -> ([f32; 3], f32) {
        let [p, v, a, w, b, c] = self.0;
        let pp = p + 2. * v + a + w + b + 0.25 * c;
        let pv = v + w + a + 1.5 * b + 0.5 * c;
        let pa = a + b + 0.5 * c;
        let s = pp + r;
        let k = [pp / s, pv / s, pa / s];
        self.0 = [
            r * k[0],
            r * k[1],
            r * k[2],
            w + 2. * b + c - k[1] * pv,
            b + c - k[2] * pv,
            c + q - k[2] * pa,
        ];
        (k, s)
    }
}

#[derive(Clone, Copy)]
pub struct Setup {
    selected: usize,
    scale: f32,
    fixed: [[f32; 3]; 3],
    initial: Cov,
    r: f32,
    q: f32,
    rate: f32,
    clip: f32,
    min: f32,
    max: f32,
    pulse: u32,
    period: u32,
    start: f32,
    end: f32,
    interval: u32,
    seed: u32,
    settle: [u32; 3],
    position: bool,
    limit: i32,
}

fn eso(hz: u32) -> [f32; 3] {
    let p = libm::expf(-TAU * hz as f32 / 1000.);
    let h = 1. - p;
    [1. - p * p * p, 1.5 * h * h * (1. + p), h * h * h]
}

impl Setup {
    // Called only in foreground during LAB parsing, never from an interrupt.
    pub fn parse(c: Config, fields: [u32; lab::LEN]) -> Option<Self> {
        let f = |i: usize| fields[i];
        let (selected, hz, walk, sigma, speed, dist, rate) = (
            f(lab::SELECTED),
            f(lab::ALTERNATE_HZ),
            f(lab::WALK_MA),
            f(lab::ENCODER_SIGMA_COUNTS),
            f(lab::INITIAL_SPEED_COUNTS_MS),
            f(lab::INITIAL_DISTURBANCE_MA),
            f(lab::ADAPT_RATE),
        );
        let (clip, min, max, pulse, period, start, end) = (
            f(lab::NIS_CAP),
            f(lab::MIN_SCALE),
            f(lab::MAX_SCALE),
            f(lab::PULSE_MS),
            f(lab::PATTERN_MS),
            f(lab::SWEEP_START_HZ),
            f(lab::SWEEP_END_HZ),
        );
        let (interval, seed, angle, rpm, ms) = (
            f(lab::RANDOM_STEP_MS),
            f(lab::SEED),
            f(lab::SETTLE_MDEG),
            f(lab::SETTLE_MRPM),
            f(lab::SETTLE_MS),
        );
        // Only what keeps the estimators and the stimulus well defined.
        // The doublet's second pulse starts half a period in.
        if selected >= ESTIMATORS
            || [hz, walk, sigma, min, interval, seed].contains(&0)
            || min > max * 1000
            || period < 2 * pulse
        {
            return None;
        }
        let scale = c.gain * 1e-6 / RAD;
        let square = |x: f32| x * x;
        let q = square(walk as f32 * 1e-6 * scale);
        let r = square(sigma as f32 * 0.001);
        let initial = Cov([
            r,
            0.,
            0.,
            square(speed as f32 * 0.001),
            0.,
            square(dist as f32 * 0.001 * scale),
        ]);
        let mut cov = initial;
        let mut steady = [0.; 3];
        for _ in 0..SETTLE_STEPS {
            steady = cov.advance(q, r).0;
        }
        if !steady.iter().all(|x| x.is_finite() && *x > 0.) {
            return None;
        }
        Some(Self {
            selected: selected as usize,
            scale,
            fixed: [eso(c.observer_hz), eso(hz), steady],
            initial,
            q,
            r,
            rate: rate as f32 * 1e-6,
            clip: clip as f32,
            min: min as f32 * 0.001,
            max: max as f32,
            pulse,
            period,
            start: start as f32,
            end: end as f32,
            interval,
            seed,
            settle: [angle, rpm, ms],
            position: matches!(c.goal, crate::motion::Goal::Position { .. }),
            limit: libm::roundf(c.sustained * 1000.) as i32,
        })
    }
}

#[derive(Clone, Copy, Default)]
struct State {
    offset: f32,
    speed: f32,
    dist: f32,
}

#[derive(Clone, Copy, Default)]
pub struct Reading {
    pub tick: u32,
    pub requested: i32,
    pub masked: i32,
    pub estimates: [i32; 5],
    pub speeds: [i32; 5],
    pub peak: i32,
    pub recovery: i32,
    pub event: u32,
}

pub struct Experiment {
    cfg: Setup,
    states: [State; 5],
    cov: [Cov; 2],
    factor: f32,
    input: Input,
    age: u32,
    stale: u32,
    random: u32,
    mask: f32,
    position: i32,
    settled: u32,
    tail: u32,
    pub reading: Reading,
}
impl Experiment {
    pub fn new(cfg: Setup, speed: f32) -> Self {
        Self {
            cfg,
            states: [State {
                speed: speed * crate::MOTION_DT / RAD,
                ..State::default()
            }; 5],
            cov: [cfg.initial; 2],
            factor: 1.,
            input: Input::default(),
            age: 0,
            stale: 0,
            random: cfg.seed,
            mask: 0.,
            position: 0,
            settled: 0,
            tail: 0,
            reading: Reading {
                recovery: -1,
                ..Reading::default()
            },
        }
    }
    pub fn update(&mut self, input: Input) -> Result<(), Fault> {
        if input.ma.abs() > self.cfg.limit || input.id < self.input.id {
            return Err(Fault::Command);
        }
        if input.id != self.input.id {
            self.age = 0;
            self.random = self.cfg.seed;
            if input.kind != 0 {
                self.reading.peak = 0;
                self.reading.recovery = -1;
                self.reading.event = input.id;
                self.tail = 0;
                self.settled = 0;
            }
        } else if input.kind != self.input.kind
            || (input.kind != 2 && input.ma != self.input.ma)
            || (self.input.kind != 0 && self.stale >= STALE)
        {
            return Err(Fault::Command);
        }
        self.stale = 0;
        self.input = input;
        Ok(())
    }
    pub fn observe(&mut self, counts: i32, mean: f32) -> Result<[f32; 3], Fault> {
        let c = &self.cfg;
        self.reading.tick += 1;
        self.position += counts;
        self.reading.masked = (self.mask * 1e6) as i32;
        for (i, x) in self.states.iter_mut().enumerate() {
            let a = x.dist + c.scale * (mean - self.mask);
            let error = counts as f32 - x.offset - x.speed - 0.5 * a;
            let k = if i < EVOLVING {
                c.fixed[i]
            } else {
                let (k, s) = self.cov[i - EVOLVING]
                    .advance(c.q * if i == ADAPTIVE { self.factor } else { 1. }, c.r);
                if i == ADAPTIVE {
                    let nis = (error * error / s).min(c.clip);
                    self.factor =
                        (self.factor * libm::expf(c.rate * (nis - 1.))).clamp(c.min, c.max);
                }
                k
            };
            x.offset = (k[0] - 1.) * error;
            x.speed += a + k[1] * error;
            x.dist += k[2] * error;
            if ![x.offset, x.speed, x.dist].iter().all(|v| v.is_finite()) {
                return Err(Fault::Request);
            }
            self.reading.estimates[i] = (x.dist / c.scale * 1e6) as i32;
            self.reading.speeds[i] = (x.speed * RPM * 1000.) as i32;
        }
        let x = self.states[c.selected];
        Ok([x.offset * RAD, x.speed * RAD * 1000., x.dist * RAD * 1e6])
    }
    pub fn demand(&mut self, velocity: f32) -> f32 {
        let c = &self.cfg;
        let t = self.age;
        let level = if self.stale >= STALE {
            0.
        } else {
            match self.input.kind {
                1 if t < c.pulse => 1.,
                2 => 1.,
                3 if t < c.period => {
                    let freq = c.start + 0.5 * (c.end - c.start) * t as f32 / c.period as f32;
                    crate::current::Rotation::bounded_sine(TAU * freq * t as f32 * 0.001)
                }
                4 if t < c.period => {
                    if t.is_multiple_of(c.interval) {
                        self.random ^= self.random << 13;
                        self.random ^= self.random >> 17;
                        self.random ^= self.random << 5;
                    }
                    self.random as f32 / 2147483648. - 1.
                }
                5 if t < c.pulse => 1.,
                5 if t >= c.period / 2 && t < c.period / 2 + c.pulse => -1.,
                _ => 0.,
            }
        };
        self.age += 1;
        self.stale += 1;
        let requested = level * self.input.ma as f32;
        if self.reading.event != 0 {
            let angle = self.position.abs() as f32 * 360000. / 131072.;
            let rpm = velocity.abs() * 60000. / TAU;
            self.reading.peak = self
                .reading
                .peak
                .max(if c.position { angle } else { rpm } as i32);
            if requested != 0. || self.mask != 0. {
                self.tail = 0;
                self.settled = 0;
                self.reading.recovery = -1;
            } else if self.reading.recovery < 0 {
                self.tail += 1;
                if (!c.position || angle <= c.settle[0] as f32) && rpm <= c.settle[1] as f32 {
                    self.settled += 1;
                    if self.settled >= c.settle[2] {
                        self.reading.recovery = (self.tail - self.settled) as i32;
                    }
                } else {
                    self.settled = 0;
                }
            }
        }
        self.reading.requested = (requested * 1000.) as i32;
        requested * 0.001
    }
    pub fn mask(&self) -> f32 {
        self.mask
    }
    pub fn applied(&mut self, delta: f32) {
        self.mask = delta;
    }
}
