//! Amplitude-invariant FOC. The only output is a set of checked timer counts.
use crate::limits::{self, MAX_A, MAX_A2, bus, milli, milli_range, offsets, protection, run};
use crate::{COUNTS, FOC_DT, Fault, RAD_PER_COUNT, model::Motor};
use core::f32::consts::{FRAC_2_PI, FRAC_PI_2, TAU};

pub const TOP: u16 = 4200; // unit: PWM period in timer ticks, 168 MHz / 2 / 20 kHz
const MID: f32 = TOP as f32 / 2.;
pub const DEAD_TICKS: u16 = 84; // fixed: 0.5 µs bridge dead time
// Center-aligned high pulses last 2 * CCR ticks before dead time. Keep
// at least 2 us commanded and the existing 720 ticks to the ADC trigger.
const MIN_COMPARE: u16 = 2 * DEAD_TICKS;
const MAX_COMPARE: u16 = 2880; // fixed: highest duty that leaves 720 ticks before the ADC trigger
const USABLE_SPAN: f32 = (MAX_COMPARE - MIN_COMPARE - 2) as f32;
// limits.rs checks run.axis_mv against 26 V * USABLE_SPAN / (TOP * sqrt(3)).
pub const MAX_AXIS_MV: i32 = run::AXIS_MV[1];
pub(crate) const MAX_AXIS_V: f32 = MAX_AXIS_MV as f32 / 1000.;
const V_PER_COUNT: f32 = 3.3 * 19. / 4095.; // unit: 3.3 V ADC behind a 19:1 divider
const A_PER_COUNT: f32 = 3.3 / (4095. * 0.04); // unit: 40 mV/A current sense
// Three balanced phase currents have squares summing to 1.5 |I|².
const PHASE_SQUARES: f32 = 1.5; // unit: Clarke transform identity

#[derive(Clone, Copy, Debug, Default)]
pub struct Dq {
    pub d: f32,
    pub q: f32,
}

#[derive(Clone, Copy)]
pub struct Rotation {
    sin: f32,
    cos: f32,
}
impl Rotation {
    pub(crate) fn pair(angle: f32) -> (f32, f32) {
        let r = Self::electrical(angle);
        (r.sin, r.cos)
    }
    pub(crate) fn bounded_sine(angle: f32) -> f32 {
        Self::electrical(angle).sin
    }
    pub fn new(angle: f32) -> Self {
        let (sin, cos) = libm::sincosf(angle);
        Self { sin, cos }
    }
    // The control loop only needs a bounded electrical angle. libm's
    // general sincosf uses software f64 on the single-precision F405.
    fn electrical(angle: f32) -> Self {
        // Reduce to the closest quadrant, leaving |x| <= pi/4.
        let quadrant = (angle * FRAC_2_PI + 0.5_f32.copysign(angle)) as i32;
        let x = angle - quadrant as f32 * FRAC_PI_2;
        let z = x * x;
        // Taylor polynomials through x^9 and x^10. Both omitted terms
        // are below 2e-9 here, smaller than f32 range reduction error.
        let s =
            x * (1. + z * (-1. / 6. + z * (1. / 120. + z * (-1. / 5040. + z * (1. / 362880.)))));
        let c = 1.
            + z * (-1. / 2.
                + z * (1. / 24. + z * (-1. / 720. + z * (1. / 40320. - z * (1. / 3628800.)))));
        let (sin, cos) = match quadrant & 3 {
            0 => (s, c),
            1 => (c, -s),
            2 => (-s, -c),
            _ => (-c, s),
        };
        Self { sin, cos }
    }
    pub fn park(self, [a, b, c]: [f32; 3]) -> Dq {
        let alpha = (2. * a - b - c) / 3.;
        let beta = (b - c) * 0.57735026;
        Dq {
            d: self.cos * alpha + self.sin * beta,
            q: self.cos * beta - self.sin * alpha,
        }
    }
    pub fn phases(self, v: Dq) -> [f32; 3] {
        let alpha = self.cos * v.d - self.sin * v.q;
        let beta = self.sin * v.d + self.cos * v.q;
        [
            alpha,
            -0.5 * alpha + 0.8660254 * beta,
            -0.5 * alpha - 0.8660254 * beta,
        ]
    }
    pub fn modulate(self, v: Dq, bus: f32) -> Result<[u16; 3], Fault> {
        if !bus.is_finite() || bus <= 0. {
            return Err(Fault::Pwm);
        }
        let [a, b, c] = self.phases(v);
        let high = a.max(b).max(c);
        let gain = f32::from(TOP) / bus;
        // Centered SVPWM until the highest phase reaches the sampling
        // ceiling. Then move all three down together, preserving line
        // voltages. Leave one count at each end for rounding.
        let half_span = (high - a.min(b).min(c)) * 0.5 * gain;
        let peak = (MID + half_span).min(f32::from(MAX_COMPARE - 1));
        let mut result = [0; 3];
        for (slot, u) in result.iter_mut().zip([a, b, c]) {
            let ticks = peak - (high - u) * gain;
            if !(f32::from(MIN_COMPARE)..=f32::from(MAX_COMPARE)).contains(&ticks) {
                return Err(Fault::Pwm);
            }
            *slot = (ticks + 0.5) as u16;
        }
        Ok(result)
    }
}

#[derive(Clone, Copy, Default)]
struct Pi {
    integral: f32,
    last: f32,
}
impl Pi {
    fn step(&mut self, error: f32, c: &Config, limit: f32) -> f32 {
        self.integral =
            (self.integral + c.ki * FOC_DT * 0.5 * (self.last + error)).clamp(-limit, limit);
        self.last = error;
        (c.kp * error + self.integral).clamp(-limit, limit)
    }
}
#[derive(Clone, Copy)]
pub struct Config {
    pub peak: f32,
    pub volts: Dq,
    pub kp: f32,
    pub ki: f32,
    pub zero: [f32; 2],
    pub electrical_offset: f32,
}
impl Config {
    pub const PAIRED_OFFSET: f32 = 4.143_551_3; // unit: measured electrical offset of the paired motor
    // fixed: gate-off check and tests run 200 mA peak, 0.48 V, P 0.55, I 1150
    pub const SYNTHETIC: Self = Self {
        peak: 0.2,
        volts: Dq { d: 0.48, q: 0.48 },
        kp: 0.55,
        ki: 1150.,
        zero: [2048.; 2],
        electrical_offset: Self::PAIRED_OFFSET,
    };
}
#[derive(Clone, Copy, Debug)]
pub struct Sample {
    pub b: u16,
    pub c: u16,
    pub bus: u16,
    pub rotor: u16,
}

#[derive(Clone, Copy, Debug)]
pub struct Output {
    pub raw_q: f32,
    pub current: Dq,
    pub voltage: Dq,
    pub applied: Dq,
    pub q_margin: f32,
    pub duty: [u16; 3],
    pub updated: bool,
}
/// Validated in the command parser. Cannot drive a sample until both
/// current offsets have been checked and fresh PI state installed.
#[derive(Clone, Copy)]
pub(crate) struct Prepared {
    pairs: u16,
    cfg: Config,
    scale: f32,
}
pub struct Foc {
    setup: Prepared,
    d: Pi,
    q: Pi,
    output: Output,
    rotation: Option<Rotation>,
}
impl Prepared {
    pub(crate) fn new(motor: Motor, cfg: Config) -> Result<Self, Fault> {
        motor.gain()?;
        let Dq { d, q } = cfg.volts;
        let ki = run::CURRENT_I[0] as f32..=run::CURRENT_I[1] as f32;
        if !milli_range(run::PEAK_MA).contains(&cfg.peak)
            || !milli_range(run::CURRENT_P_MILLI).contains(&cfg.kp)
            || !ki.contains(&cfg.ki)
            || ![d, q].iter().all(|x| milli_range(run::AXIS_MV).contains(x))
            || !(-TAU..=TAU).contains(&cfg.electrical_offset)
        {
            return Err(Fault::Config);
        }
        // Worst-case phase spread over one electrical turn is sqrt(3) * |v|.
        let scale = USABLE_SPAN / (f32::from(TOP) * libm::sqrtf(3. * (d * d + q * q)));
        Ok(Self {
            pairs: motor.pairs,
            cfg,
            scale,
        })
    }
    pub(crate) fn start(mut self, zero: [f32; 2]) -> Result<Foc, Fault> {
        let valid = offsets::ADC[0] as f32..=offsets::ADC[1] as f32;
        if !zero.iter().all(|x| valid.contains(x)) {
            return Err(Fault::Config);
        }
        self.cfg.zero = zero;
        Ok(Foc {
            setup: self,
            d: Pi::default(),
            q: Pi::default(),
            output: Output {
                raw_q: 0.,
                current: Dq::default(),
                voltage: Dq::default(),
                applied: Dq::default(),
                q_margin: self.cfg.volts.q,
                duty: [TOP / 2; 3],
                updated: false,
            },
            rotation: None,
        })
    }
}
impl Foc {
    pub fn new(motor: Motor, mut cfg: Config) -> Result<Self, Fault> {
        // The board parser only accepts the paired, already reduced offset.
        // Keep general range reduction out of that three-sector image.
        cfg.electrical_offset %= TAU;
        Prepared::new(motor, cfg)?.start(cfg.zero)
    }
    pub fn needs_angle(&self) -> bool {
        self.rotation.is_none()
    }

    /// One carrier sample. Acquire the angle on the first carrier. Reuse
    /// that rotation on the second with the latest filtered current to
    /// update the preloads. Both carriers check fresh shunts and bus.
    pub fn step(&mut self, input: Sample, request: f32) -> Result<Output, Fault> {
        if !limits::within(input.bus, bus::RUNNING_ADC) {
            return Err(Fault::Bus);
        }
        if i32::from(input.rotor) >= COUNTS {
            return Err(Fault::Encoder);
        }
        let c = &self.setup.cfg;
        if !request.is_finite() || request.abs() > c.peak {
            return Err(Fault::Request);
        }
        let ib = (f32::from(input.b) - c.zero[0]) * A_PER_COUNT;
        let ic = (f32::from(input.c) - c.zero[1]) * A_PER_COUNT;
        let ia = -ib - ic;
        if ia.abs().max(ib.abs()).max(ic.abs())
            >= (c.peak + milli(protection::PHASE_MARGIN_MA)).min(MAX_A)
        {
            return Err(Fault::Phase);
        }
        if ia * ia + ib * ib + ic * ic >= PHASE_SQUARES * MAX_A2 {
            return Err(Fault::Vector);
        }
        let previous = self.rotation.take();
        let rot = previous.unwrap_or_else(|| {
            let count = input.rotor.wrapping_mul(self.setup.pairs).wrapping_neg() & 16383;
            Rotation::electrical(f32::from(count) * RAD_PER_COUNT - c.electrical_offset)
        });
        let raw = rot.park([ia, ib, ic]);
        // The 100 us filter still receives every 50 us ADC conversion.
        let i = &mut self.output.current;
        i.d += (raw.d - i.d) / 3.;
        i.q += (raw.q - i.q) / 3.;
        if i.d.abs().max(i.q.abs()) >= (c.peak + milli(protection::AXIS_MARGIN_MA)).min(MAX_A) {
            return Err(Fault::Axis);
        }
        if i.d * i.d + i.q * i.q >= MAX_A2 {
            return Err(Fault::Vector);
        }
        self.output.raw_q = raw.q;
        self.output.updated = previous.is_some();
        if previous.is_none() {
            self.rotation = Some(rot);
            return Ok(self.output);
        }
        let bus = f32::from(input.bus) * V_PER_COUNT;
        let scale = (bus * self.setup.scale).min(1.);
        let limits = Dq {
            d: c.volts.d * scale,
            q: c.volts.q * scale,
        };
        let v = Dq {
            d: self.d.step(-i.d, c, limits.d),
            q: self.q.step(request - i.q, c, limits.q),
        };
        if !v.d.is_finite() || !v.q.is_finite() || v.d.abs() > limits.d || v.q.abs() > limits.q {
            return Err(Fault::Voltage);
        }
        let duty = rot.modulate(v, bus)?;
        let applied = rot.park(duty.map(|n| (f32::from(n) - MID) * bus / f32::from(TOP)));
        self.output.voltage = v;
        self.output.applied = applied;
        self.output.q_margin = limits.q - v.q.abs();
        self.output.duty = duty;
        Ok(self.output)
    }
}
