//! One owner for transitions, feedback and gate intent. Hardware faults
//! abort the cycle and force the bridge off before the next interrupt.
use crate::{
    Fault, HZ, RAD_PER_COUNT,
    command::{Command, Settings},
    current::{Config, Dq, Foc, Sample},
    displacement,
    driver::{self, Calibration},
    limits::{
        self, bus, encoder, motion as m, mrpm_rad_s, offsets, oscillate, pendulum, probe, session,
        trace,
    },
    motion::{self, Feedback, Goal, Window},
    protection::{Exposure, Guard, Release, Stop},
};

#[derive(Clone, Copy, PartialEq, Eq, Default, Debug)]
pub enum Phase {
    #[default]
    Idle,
    Test,
    Offsets,
    Drive,
    Stopping,
    Halt,
    Pause,
    Restart,
}
impl Phase {
    pub fn gate(self) -> bool {
        matches!(self, Self::Offsets | Self::Drive | Self::Stopping)
    }
    pub fn pwm(self) -> bool {
        matches!(
            self,
            Self::Test | Self::Drive | Self::Stopping | Self::Restart
        )
    }
}

#[derive(Default, Clone, Copy)]
pub struct Report {
    pub tick: u32,
    pub reference: Option<i32>,
    pub formula_checked: bool,
    pub phase: Phase,
    pub ready: bool,
    pub checked: bool,
    pub balance: bool,
    pub learning: bool,
    pub rotor: u16,
    pub position: i32,
    pub teach: i32,
    pub epoch: u32,
    pub drive_origin: i32,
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
    // Last test carrier, disabled interval and first neutral carrier.
    pub restart: [[u32; 6]; 3],
    pub restart_count: u32,
}

impl Report {
    /// CCR readback is the preload. The pin check independently tests the
    /// physical levels at the following ADC interrupt.
    pub fn check_restart_compare(&self) -> Result<(), Fault> {
        let (index, expected) = match self.phase {
            Phase::Pause => (1, 0),
            Phase::Restart => (2, u32::from(crate::current::TOP / 2)),
            _ => return Ok(()),
        };
        if self.restart[index][3..] != [expected; 3] {
            return Err(Fault::Pwm);
        }
        Ok(())
    }

    fn test_ticks(&self) -> u32 {
        if self.balance && !self.learning {
            crate::balance_coefficients::RUN_MS as u32 * crate::MOTION_DIV
        } else {
            session::TEST_TICKS as u32
        }
    }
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
    path: Option<crate::trajectory::Plan>,
    rehearsal: Option<crate::learning::Parameters>,
    pub report: Report,
    tracking: bool,
    last_speed_rotor: u16,
    age: u32,
    stamp: u32,
    calibration: Calibration,
    settings: Option<Settings>,
    control: Option<Loop>,
    heat: Exposure,
    test_heat: Exposure,
    pub saw_high: bool,
}

pub const PROBE_LEN: u32 = trace::SAMPLES as u32;
const OUTPUT_COUNTS: i32 = crate::COUNTS * crate::motion::GEAR as i32;
const RAD_PER_OUTPUT_COUNT: f32 = RAD_PER_COUNT / crate::motion::GEAR;

pub struct Update {
    pub lab: bool,
    pub push: Option<crate::experiment::Input>,
    pub trace: Option<(u32, u32)>,
    pub target: Option<motion::Target>,
    pub duty: Option<[u16; 3]>,
    pub mechanical: Option<u32>,
    pub window: Option<(Feedback, Option<motion::Config>)>,
}

fn filter_speed(speed: &mut f32, counts: i32) -> Result<(), Fault> {
    if counts.abs() >= limits::window_counts() {
        return Err(Fault::Speed);
    }
    *speed += (counts as f32 * (RAD_PER_OUTPUT_COUNT / crate::MOTION_DT) - *speed) * 0.125;
    if speed.abs() > mrpm_rad_s(m::SPEED_TRIP_MRPM) {
        return Err(Fault::Speed);
    }
    Ok(())
}

fn check_speed(motion: motion::Config, lab: bool, speed: f32) -> Result<(), Fault> {
    if (lab
        || matches!(
            motion.goal,
            Goal::Current(_) | Goal::Impedance { .. } | Goal::Probe | Goal::Balance { .. }
        ))
        && speed.abs() > motion.max_speed
    {
        return Err(Fault::Speed);
    }
    Ok(())
}

impl Bench {
    pub fn restart_stage(&self) -> Option<usize> {
        match self.report.phase {
            Phase::Test if self.age + 1 == self.report.test_ticks() => Some(0),
            Phase::Pause if self.age == 0 => Some(1),
            Phase::Restart => Some(2),
            _ => None,
        }
    }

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
        if (self.report.balance || self.path.is_some()) && self.report.phase.gate() {
            self.report.balance = false;
            self.report.learning = false;
            self.report.checked = false;
        }
        self.report.phase = Phase::Idle;
        self.report.ready = false;
        self.report.request = 0.;
        self.last_speed_rotor = self.report.rotor;
        self.settings = None;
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
            speed: cfg.motion.initial_speed,
            first: true,
            pending: None,
            streaming: false,
        });
        self.age = 0;
        if self.report.phase == Phase::Drive {
            self.report.drive_origin = self.report.teach;
            self.report.position = cfg.motion.start_position();
        }
        self.report.thresholds = cfg.warnings;
        Ok(())
    }

    fn idle(&mut self, cmd: Option<Command>) -> Result<(), Fault> {
        self.heat.idle();
        let s = &mut self.report;
        s.exposure = self.heat.fraction();
        s.ready = true;
        let Some(Command::Check(tick, cfg) | Command::Run(tick, cfg)) = cmd else {
            return Ok(());
        };
        s.reference = None;
        s.run = tick;
        if s.tick.wrapping_sub(tick) > session::COMMAND_AGE_TICKS as u32 {
            return Err(Fault::Command);
        }
        self.stamp = tick;
        self.age = 0;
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
                || self.path != cfg.path
                || self.rehearsal != params
                || s.balance != matches!(cfg.motion.goal, Goal::Balance { .. })
            {
                return Err(Fault::Unchecked);
            }
            if !limits::within(s.bus, bus::START_ADC) {
                return Err(Fault::Bus);
            }
            if let Goal::Oscillate(c) = cfg.motion.goal
                && s.teach.abs_diff(c.start) > oscillate::START_COUNTS as u32
            {
                return Err(Fault::Travel);
            }
            if let Goal::Balance { zero, learning, .. } = cfg.motion.goal
                && (s.teach.abs_diff(zero) > pendulum::ZERO_COUNTS as u32
                    || (learning.is_none()
                        && s.speed.abs() > crate::balance_coefficients::START_RATE))
            {
                return Err(Fault::Unchecked);
            }
            self.settings = Some(cfg);
            self.calibration = Calibration::default();
            s.phase = Phase::Offsets;
        } else {
            s.checked = false;
            s.restart = Default::default();
            s.restart_count = 0;
            self.path = cfg.path;
            s.formula_checked = self.path.is_some();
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
        if !limits::within(s.bus, bus::RUNNING_ADC) {
            return Err(Fault::Bus);
        }
        if i32::from(input.rotor) >= crate::COUNTS {
            return Err(Fault::Encoder);
        }
        let delta = displacement(s.rotor, input.rotor);
        s.rotor = input.rotor;
        let phase = s.phase;
        if !self.tracking {
            self.tracking = true;
            self.last_speed_rotor = s.rotor;
        } else if !matches!(phase, Phase::Drive | Phase::Stopping | Phase::Halt) {
            let jump = match phase {
                Phase::Offsets => {
                    encoder::MAX_COUNTS_PER_CARRIER * Calibration::angle_interval(self.age + 1)
                }
                Phase::Test if self.age == 0 => encoder::MAX_COUNTS_PER_CARRIER,
                _ => motion::MAX_DELTA,
            };
            if delta.abs() > jump {
                if phase != Phase::Idle {
                    return Err(Fault::Encoder);
                }
                s.checked = false;
                s.epoch = s.epoch.wrapping_add(1);
            }
            s.teach = s.teach.wrapping_add(delta);
            s.position = (s.position + delta) % OUTPUT_COUNTS;
            if phase != Phase::Offsets && tick.is_multiple_of(200) {
                // Idle and gate-off Check use real 10 ms encoder windows.
                s.speed =
                    displacement(self.last_speed_rotor, s.rotor) as f32 * (RAD_PER_COUNT * 12.5);
                self.last_speed_rotor = s.rotor;
            }
        }
        if phase == Phase::Idle {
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
        if stop && !matches!(phase, Phase::Drive | Phase::Stopping) {
            self.off();
            return Ok(None);
        }
        if matches!(phase, Phase::Offsets | Phase::Drive) {
            let timeout = session::KEEP_TIMEOUT_TICKS as u32;
            if tick.wrapping_sub(self.stamp) >= timeout {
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
                    || tick.wrapping_sub(stamp) > session::COMMAND_AGE_TICKS as u32
                    || !(1..timeout).contains(&stamp.wrapping_sub(self.stamp))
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
        if phase == Phase::Pause {
            // Match the powered offset interval, without gate or driver SPI.
            if self.age == (offsets::SETTLE_SAMPLES + offsets::SAMPLES) as u32 {
                s.phase = Phase::Restart;
            }
            return Ok(None);
        }
        if phase == Phase::Restart {
            // ADC already verified the first neutral sample with the gate low.
            s.checked = true;
            self.off();
            return Ok(None);
        }
        if phase == Phase::Offsets {
            // Align measured 1 ms windows to end exactly at PWM enable.
            // Start after the driver has returned SPI to the encoder.
            let settle = limits::offsets::SETTLE_SAMPLES as u32;
            let remaining = settle + limits::offsets::SAMPLES as u32 - self.age;
            if self.age >= settle && remaining.is_multiple_of(crate::MOTION_DIV) {
                if self.age < settle + crate::MOTION_DIV {
                    s.speed = 0.;
                } else {
                    let counts = displacement(self.last_speed_rotor, s.rotor);
                    filter_speed(&mut s.speed, counts)?;
                }
                self.last_speed_rotor = s.rotor;
            }
            if self.age > settle
                && let Some(zero) = self.calibration.sample([input.b, input.c])?
            {
                let mut cfg = self.settings.take().ok_or(Fault::Config)?;
                cfg.motion.initial_speed = s.speed;
                check_speed(cfg.motion, cfg.lab.is_some(), s.speed)?;
                match &mut cfg.motion.goal {
                    Goal::Balance {
                        zero,
                        travel,
                        learning,
                        ..
                    } => {
                        if learning.is_none()
                            && s.speed.abs() > crate::balance_coefficients::START_RATE
                        {
                            return Err(Fault::Speed);
                        }
                        *zero = s.teach.wrapping_sub(*zero);
                        if zero.unsigned_abs() > pendulum::ZERO_COUNTS as u32 {
                            return Err(Fault::Travel);
                        }
                        if zero.abs() as f32 * RAD_PER_OUTPUT_COUNT >= *travel {
                            return Err(Fault::Capture);
                        }
                    }
                    Goal::Oscillate(c) => {
                        // Keep both taught endpoints fixed while coasting.
                        c.offset = c.start.wrapping_sub(s.teach) as f32 * RAD_PER_OUTPUT_COUNT;
                        if !c.valid(cfg.motion.max_speed, cfg.motion.acceleration) {
                            return Err(Fault::Travel);
                        }
                    }
                    Goal::Indexed(index) => index.start(s.position)?,
                    _ => (),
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
        let position = if dry {
            // Repeat each encoder frame across the two carrier samples.
            // One ADC count of alternating noise exercises nonzero feedback.
            let sample_age = (self.age - 1) | 1;
            let simulated = (sample_age % HZ) * OUTPUT_COUNTS as u32 / HZ;
            input.rotor = (simulated.wrapping_neg() & 16383) as u16;
            input.b = if self.age & 1 == 0 { 2047 } else { 2049 };
            input.c = 2048;
            simulated as i32
        } else {
            let max_delta = if self.age == 1 {
                encoder::MAX_COUNTS_PER_CARRIER
            } else {
                motion::MAX_DELTA
            };
            if delta.abs() > max_delta {
                return Err(Fault::Encoder);
            }
            // Track the physical shaft through drive and coast, independent of
            // run-relative targets, modulo position and synthetic rehearsal.
            s.teach = s.teach.wrapping_add(delta);
            s.position += delta;
            s.position
        };
        if let Goal::Balance {
            travel, learning, ..
        } = motion.goal
        {
            let reference = if learning.is_none() {
                crate::balance::reference((self.age / crate::MOTION_DIV) as usize)
            } else {
                0.
            };
            if !dry && (position as f32 * RAD_PER_OUTPUT_COUNT - reference).abs() >= travel {
                return Err(Fault::Capture);
            }
        } else if let Some(travel) = control.lab {
            if position.abs() as f32 * RAD_PER_OUTPUT_COUNT >= travel {
                return Err(Fault::Travel);
            }
        } else if probe {
            if position.abs() > probe::TRAVEL_COUNTS {
                return Err(Fault::Travel);
            }
        } else if let Goal::Indexed(index) = motion.goal {
            index.guard(position)?;
        } else if let Goal::Oscillate(crate::oscillation::Cycle { travel, .. })
        | Goal::Position { travel, .. }
        | Goal::Impedance { travel } = motion.goal
        {
            if position.abs() as f32 * RAD_PER_OUTPUT_COUNT >= travel {
                return Err(Fault::Travel);
            }
        } else {
            s.position %= OUTPUT_COUNTS;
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
            // Bipolar steps, no net command over a period.
            let levels = probe::LEVELS_MA;
            let level = (self.age - 1) / probe::LEVEL_SAMPLES as u32 % levels.len() as u32;
            limits::milli(levels[level as usize])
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
            if i32::from(*age) >= limits::protection::PERSIST_SAMPLES && !dry {
                s.warnings |= 128 << k;
            }
        }
        let mut window = None;
        let mut mechanical = None;
        if let Some(w) = control
            .window
            .sample(input.rotor, &output, heat.fraction())?
        {
            filter_speed(&mut control.speed, w.counts)?;
            if !dry {
                check_speed(motion, control.lab.is_some(), control.speed)?;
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
                // Ordinary PWM checks retain the fixed trajectory. Hanging
                // rehearsal exercises the same feedforward as the powered run.
                if let Some(p) = self.path
                    && (!dry || s.learning)
                {
                    let ms = self.age / crate::MOTION_DIV - 1;
                    // Without a time limit the plan repeats until Stop.
                    let looped = !dry && control.duration == 0;
                    s.reference = Some(match p.value(ms, looped) {
                        Some(v) => v,
                        None if dry => 0,
                        None => return Err(Fault::Command),
                    });
                }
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
        if dry && self.age == s.test_ticks() {
            if !self.saw_high {
                return Err(Fault::NoHigh);
            }
            self.off();
            self.age = 0;
            self.report.phase = Phase::Pause;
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
