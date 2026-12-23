//! One owner for transitions, feedback and gate intent. Hardware faults
//! abort the cycle and force the bridge off before the next interrupt.
use crate::{
    Fault, HZ, RAD_PER_COUNT,
    command::{Command, Settings},
    current::{Config, Dq, Foc, Sample},
    displacement,
    driver::{self, Calibration},
    motion::{self, Feedback, Goal, Window},
    protection::{Exposure, Guard, Release, Stop},
};
use core::f32::consts::TAU;

#[derive(Clone, Copy, PartialEq, Eq, Default, Debug)]
pub enum Phase {
    #[default]
    Idle,
    Test,
    Offsets,
    Drive,
    Stopping,
    Halt,
}
impl Phase {
    pub fn gate(self) -> bool {
        matches!(self, Self::Offsets | Self::Drive | Self::Stopping)
    }
    pub fn pwm(self) -> bool {
        matches!(self, Self::Test | Self::Drive | Self::Stopping)
    }
}

#[derive(Default, Clone, Copy)]
pub struct Report {
    pub tick: u32,
    pub phase: Phase,
    pub ready: bool,
    pub checked: bool,
    pub balance: bool,
    pub learning: bool,
    pub rotor: u16,
    pub position: i32,
    pub teach: i32,
    pub speed: f32,
    pub current: Dq,
    pub voltage: Dq,
    pub request: f32,
    pub bus: u16,
    pub run: u32,
    pub warnings: u16,
    pub thresholds: [i32; 2],
    pub exposure: f32,
    pub headroom: f32,
}

struct Loop {
    recorder: crate::learning::Recorder,
    lab: Option<f32>,
    push: Option<crate::experiment::Input>,
    motion: motion::Config,
    duration: u32,
    foc: Foc,
    window: Window,
    guard: Guard,
    release: Release,
    outside: [u16; 2],
    speed: f32,
    first: bool,
    pending: Option<motion::Target>,
    streaming: bool,
}

#[derive(Default)]
pub struct Bench {
    rehearsal: Option<crate::learning::Parameters>,
    pub report: Report,
    stable: u32,
    last_speed_rotor: u16,
    anchor: u16,
    age: u32,
    stamp: u32,
    calibration: Calibration,
    settings: Option<Settings>,
    control: Option<Loop>,
    heat: Exposure,
    test_heat: Exposure,
    pub saw_high: bool,
}

pub const PROBE_LEN: u32 = 4096;

pub struct Update {
    pub lab: bool,
    pub push: Option<crate::experiment::Input>,
    pub trace: Option<(u32, u32)>,
    pub target: Option<motion::Target>,
    pub duty: Option<[u16; 3]>,
    pub mechanical: Option<u32>,
    pub window: Option<(Feedback, Option<motion::Config>)>,
}

impl Bench {
    pub fn needs_angle(&self) -> bool {
        self.control.as_ref().is_none_or(|c| c.foc.needs_angle())
    }
    pub fn driver_command(&self) -> Option<u16> {
        if self.report.phase == Phase::Offsets {
            self.calibration.command(self.age + 1)
        } else {
            None
        }
    }
    pub fn driver_reply(&mut self, word: u16) -> Result<(), Fault> {
        self.calibration.verify(word)
    }
    pub fn check_driver(&self) -> bool {
        self.report.phase.gate()
            && (self.report.phase != Phase::Offsets || self.age + 1 >= driver::START)
    }
    fn off(&mut self) {
        if self.report.balance && self.report.phase != Phase::Test {
            self.report.balance = false;
            self.report.learning = false;
            self.report.checked = false;
        }
        self.report.phase = Phase::Idle;
        self.report.ready = false;
        self.report.request = 0.;
        self.report.speed = 0.;
        self.stable = 0;
        self.control = None;
    }
    fn begin(&mut self, cfg: Settings, rotor: u16, zero: [f32; 2]) -> Result<(), Fault> {
        self.control = Some(Loop {
            recorder: Default::default(),
            lab: cfg.lab,
            push: None,
            motion: cfg.motion,
            duration: cfg.duration,
            foc: cfg.foc.start(zero)?,
            window: Window::new(rotor)?,
            guard: Guard::default(),
            release: Release::default(),
            outside: [0; 2],
            speed: 0.,
            first: true,
            pending: None,
            streaming: false,
        });
        self.age = 0;
        self.report.position = match cfg.motion.goal {
            Goal::Balance { zero, .. } => zero,
            _ => 0,
        };
        self.report.speed = 0.;
        self.report.thresholds = cfg.warnings;
        Ok(())
    }

    fn idle(&mut self, cmd: Option<Command>) -> Result<(), Fault> {
        self.heat.idle();
        let s = &mut self.report;
        s.exposure = self.heat.fraction();
        if self.stable == 0 || displacement(self.anchor, s.rotor).abs() > 16 {
            self.anchor = s.rotor;
            self.stable = 0;
        }
        self.stable = (self.stable + 1).min(HZ);
        s.ready = self.stable == HZ;
        let Some(Command::Check(tick, cfg) | Command::Run(tick, cfg)) = cmd else {
            return Ok(());
        };
        s.run = tick;
        if !s.ready {
            s.warnings |= 8;
            return Ok(());
        }
        if s.tick.wrapping_sub(tick) > 2400 {
            return Err(Fault::Command);
        }
        self.stamp = tick;
        self.age = 0;
        self.anchor = s.rotor;
        self.stable = 0;
        s.ready = false;
        s.warnings = 0;
        s.current = Dq::default();
        s.voltage = Dq::default();
        let params = match cfg.motion.goal {
            Goal::Balance { learning, .. } => learning,
            _ => None,
        };
        let learning = params.is_some();
        if matches!(cmd, Some(Command::Run(..))) {
            if !s.checked
                || self.rehearsal != params
                || s.balance != matches!(cfg.motion.goal, Goal::Balance { .. })
            {
                return Err(Fault::Unchecked);
            }
            if !(1503..=1632).contains(&s.bus) {
                return Err(Fault::Bus);
            }
            if let Goal::Oscillate(c) = cfg.motion.goal
                && s.teach.abs_diff(c.start) > 36
            {
                return Err(Fault::Travel);
            }
            if let Goal::Balance { zero, .. } = cfg.motion.goal
                && s.teach.abs_diff(zero) > 36
            {
                return Err(Fault::Unchecked);
            }
            self.settings = Some(cfg);
            self.calibration = Calibration::default();
            s.phase = Phase::Offsets;
        } else {
            s.checked = false;
            self.rehearsal = params;
            s.learning = learning;
            s.balance = matches!(cfg.motion.goal, Goal::Balance { .. });
            s.phase = Phase::Test;
            self.saw_high = false;
            self.test_heat = Exposure::default();
            self.begin(cfg, 0, Config::SYNTHETIC.zero)?;
        }
        Ok(())
    }

    pub fn step(
        &mut self,
        tick: u32,
        mut input: Sample,
        cmd: Option<Command>,
        request: f32,
    ) -> Result<Option<Update>, Fault> {
        let s = &mut self.report;
        s.tick = tick;
        s.bus = input.bus;
        if !(1372..=1698).contains(&s.bus) {
            return Err(Fault::Bus);
        }
        if input.rotor >= 16384 {
            return Err(Fault::Encoder);
        }
        let delta = displacement(s.rotor, input.rotor);
        s.rotor = input.rotor;
        let phase = s.phase;
        if phase == Phase::Idle {
            if self.stable == 0 {
                self.last_speed_rotor = s.rotor;
            } else {
                if delta.abs() > motion::MAX_DELTA {
                    s.checked = false;
                }
                s.teach = s.teach.wrapping_add(delta);
                s.position = (s.position + delta) % 131072;
                if tick.is_multiple_of(200) {
                    s.speed = displacement(self.last_speed_rotor, s.rotor) as f32
                        * (RAD_PER_COUNT * 12.5);
                    self.last_speed_rotor = s.rotor;
                }
            }
            self.idle(cmd)?;
            return Ok(None);
        }
        if phase == Phase::Halt {
            return Ok(None);
        }
        if matches!(
            cmd,
            Some(Command::Check(..) | Command::Run(..) | Command::Invalid)
        ) {
            return Err(Fault::Command);
        }
        let stop = matches!(cmd, Some(Command::Stop));
        if matches!(phase, Phase::Offsets | Phase::Test)
            && (stop || displacement(self.anchor, s.rotor).abs() > 16)
        {
            if !stop {
                s.warnings |= 8;
            }
            self.off();
            return Ok(None);
        }
        if matches!(phase, Phase::Offsets | Phase::Drive) {
            if tick.wrapping_sub(self.stamp) >= 4000 {
                return Err(Fault::Timeout);
            }
            if let Some(
                Command::Keep(stamp, run)
                | Command::Push(stamp, run, _)
                | Command::Set(stamp, run, _)
                | Command::Index(stamp, run, _),
            ) = cmd
            {
                if run != s.run
                    || tick.wrapping_sub(stamp) > 2400
                    || !(1..4000).contains(&stamp.wrapping_sub(self.stamp))
                {
                    return Err(Fault::Command);
                }
                match (cmd, self.control.as_mut()) {
                    (Some(Command::Push(_, _, input)), Some(c))
                        if c.lab.is_some() && c.push.is_none() =>
                    {
                        c.push = Some(input);
                        c.streaming = true;
                    }
                    (Some(Command::Push(..)), _) => return Err(Fault::Command),
                    (Some(Command::Set(_, _, target)), Some(c))
                        if matches!(c.motion.goal, Goal::Impedance { .. }) =>
                    {
                        c.streaming = true;
                        c.pending = Some(target);
                    }
                    (Some(Command::Index(_, _, angle)), Some(c)) => {
                        let Goal::Indexed(ref mut index) = c.motion.goal else {
                            return Err(Fault::Command);
                        };
                        if angle != index.target {
                            // A cadence boundary does not require rest. Index::advance
                            // checks the preceding target against measured position.
                            if s.speed.abs() > c.motion.max_speed || c.first || c.pending.is_some()
                            {
                                return Err(Fault::Command);
                            }
                            index.advance(&mut s.position, angle)?;
                            c.pending = Some(motion::Target {
                                angle,
                                ..Default::default()
                            });
                        }
                        c.streaming = true;
                    }
                    (Some(Command::Set(..) | Command::Index(..)), _) => return Err(Fault::Command),
                    (_, Some(c)) if c.streaming => return Err(Fault::Command),
                    _ => (),
                }
                self.stamp = stamp;
            }
        }
        self.age = self.age.wrapping_add(1);
        if phase == Phase::Offsets {
            if self.age > 400
                && let Some(zero) = self.calibration.sample([input.b, input.c])?
            {
                let mut cfg = self.settings.take().ok_or(Fault::Config)?;
                if let Goal::Balance { ref mut zero, .. } = cfg.motion.goal {
                    *zero = s.teach.wrapping_sub(*zero) + displacement(self.anchor, s.rotor);
                    if zero.unsigned_abs() > 36 {
                        return Err(Fault::Travel);
                    }
                }
                s.phase = Phase::Drive;
                let rotor = s.rotor;
                self.begin(cfg, rotor, zero)?;
            }
            return Ok(None);
        }
        let control = self.control.as_mut().ok_or(Fault::Config)?;
        let motion = control.motion;
        let dry = phase == Phase::Test;
        let probe = matches!(motion.goal, Goal::Probe);
        if dry {
            // Repeat each encoder frame across the two carrier samples.
            // One ADC count of alternating noise exercises nonzero feedback.
            let sample_age = (self.age - 1) | 1;
            input.rotor = ((sample_age * 131072 / HZ).wrapping_neg() & 16383) as u16;
            input.b = if self.age & 1 == 0 { 2047 } else { 2049 };
            input.c = 2048;
        }
        // The first acquisition follows the last setup sample by one carrier.
        // Following acquisitions are separated by two. The held tick has no
        // displacement. Test uses the real rotor for stationary supervision.
        let max_delta = if self.age == 1 { 12 } else { motion::MAX_DELTA };
        if delta.abs() > max_delta {
            return Err(Fault::Encoder);
        }
        s.position += delta;
        if let Goal::Balance { travel, .. } = motion.goal {
            if !dry && s.position.abs() as f32 * (RAD_PER_COUNT / 8.) >= travel {
                return Err(Fault::Capture);
            }
        } else if let Some(travel) = control.lab {
            if s.position.abs() as f32 * (RAD_PER_COUNT / 8.) >= travel {
                return Err(Fault::Travel);
            }
        } else if probe {
            if s.position.abs() > 127 {
                return Err(Fault::Travel);
            }
        } else if let Goal::Indexed(index) = motion.goal {
            index.guard(s.position)?;
        } else if let Goal::Oscillate(crate::oscillation::Cycle { travel, .. })
        | Goal::Position { travel, .. }
        | Goal::Impedance { travel } = motion.goal
        {
            if s.position.abs() as f32 * (RAD_PER_COUNT / 8.) >= travel {
                return Err(Fault::Travel);
            }
        } else {
            s.position %= 131072;
        }
        if stop
            || (probe && self.age > PROBE_LEN)
            || (control.duration != 0 && self.age > control.duration)
        {
            s.phase = Phase::Stopping;
        }
        let previous = s.request;
        s.request = if s.phase == Phase::Stopping {
            Release::next(previous)
        } else if probe {
            // Bipolar steps, 6.4 ms per level, no net command over a period.
            [0.08, 0.18, -0.08, -0.18][((self.age - 1) / 128 % 4) as usize]
        } else {
            request
        };
        let output = control.foc.step(input, s.request)?;
        s.current = output.current;
        s.voltage = output.voltage;
        s.headroom = output.q_margin;
        let heat = if dry {
            &mut self.test_heat
        } else {
            &mut self.heat
        };
        let guard = control
            .guard
            .sample(heat, motion.sustained, s.request, output.current);
        if !dry {
            s.exposure = heat.fraction();
        }
        guard?;
        if !dry && output.q_margin == 0. {
            s.warnings |= 64;
        }
        for (k, err) in [s.request - s.current.q, s.current.d]
            .into_iter()
            .enumerate()
        {
            let age = &mut control.outside[k];
            *age = if (err * 1000.).abs() > s.thresholds[k] as f32 {
                age.saturating_add(1)
            } else {
                0
            };
            if *age >= 200 && !dry {
                s.warnings |= 128 << k;
            }
        }
        let mut window = None;
        let mut mechanical = None;
        if let Some(w) = control
            .window
            .sample(input.rotor, &output, heat.fraction())?
        {
            if w.counts.abs() >= 142 {
                return Err(Fault::Speed);
            }
            control.speed += (w.counts as f32 * (RAD_PER_COUNT * 125.) - control.speed) * 0.125;
            if control.speed.abs() > 63. * TAU / 60.
                || ((control.lab.is_some()
                    || matches!(
                        motion.goal,
                        Goal::Current(_)
                            | Goal::Impedance { .. }
                            | Goal::Probe
                            | Goal::Balance { .. } if !dry
                    ))
                    && control.speed.abs() > motion.max_speed)
            {
                return Err(Fault::Speed);
            }
            if !dry {
                s.speed = control.speed;
            }
            if s.phase != Phase::Stopping && !probe {
                // The PWM test rotor spins at 60 rpm. TIM2 supplies its own
                // simulated pendulum while the gate is held low.
                let w = if dry && s.balance {
                    Feedback {
                        counts: 0,
                        mean_q: 0.,
                        ..w
                    }
                } else {
                    w
                };
                mechanical = match motion.goal {
                    Goal::Balance {
                        learning: Some(params),
                        ..
                    } => control.recorder.push(w, params.divider),
                    _ => Some(w.trace_word()),
                };
                window = Some((w, core::mem::take(&mut control.first).then_some(motion)));
            }
        }
        if s.phase == Phase::Stopping {
            match control.release.sample(previous, output.current)? {
                Stop::Ramp(_) => (),
                result => {
                    if result == Stop::OffWithNoise {
                        s.warnings |= 512;
                    }
                    self.off();
                    return Ok(None);
                }
            }
        }
        if dry && self.age == 10000 {
            if !self.saw_high {
                return Err(Fault::NoHigh);
            }
            s.checked = true;
            self.off();
            return Ok(None);
        }
        let trace = if probe && s.phase == Phase::Drive {
            // Signed mA, mV and output displacement counts, packed for RAM.
            let q = (output.raw_q * 1000.) as i32;
            let mv = (output.applied.q * 1000.) as i32;
            Some((
                self.age - 1,
                (q as u32 & 4095) | ((mv as u32 & 4095) << 12) | ((s.position as u32) << 24),
            ))
        } else {
            None
        };
        Ok(Some(Update {
            mechanical,
            lab: control.lab.is_some(),
            push: if window.is_some() {
                control.push.take()
            } else {
                None
            },
            trace,
            target: if window.is_some() {
                control.pending.take()
            } else {
                None
            },
            duty: output.updated.then_some(output.duty),
            window,
        }))
    }
}
