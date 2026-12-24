//! Integer USB commands. Parse and validate before publishing to the ADC.
use crate::{
    Fault, current,
    learning::Parameters,
    limits::{self, balance, index, lab as l, learn, mdeg_rad, probe, run, within},
    model::Motor,
    motion::{self, Goal},
};
use core::f32::consts::TAU;

const OSCILLATE: i32 = 6; // unit: wire mode number
const LEARN: i32 = 8; // unit: wire mode number

#[derive(Clone, Copy)]
pub struct Settings {
    pub(crate) lab: Option<f32>,
    pub(crate) foc: current::Prepared,
    pub(crate) motion: motion::Config,
    pub(crate) duration: u32,
    pub(crate) warnings: [i32; 2],
}

#[derive(Clone, Copy)]
pub enum Command {
    Check(u32, Settings),
    Run(u32, Settings),
    Keep(u32, u32),
    Push(u32, u32, crate::experiment::Input),
    Set(u32, u32, motion::Target),
    Index(u32, u32, f32),
    Stop,
    Invalid,
}

pub fn parse(bytes: &[u8]) -> Command {
    parse_line(bytes).unwrap_or(Command::Invalid)
}

/// Parse the opt-in lab packet in USB foreground. Reject the whole frame on
/// any invalid extra field. Ordinary RUN cannot activate a disturbance.
pub fn lab(bytes: &[u8]) -> Option<(Command, crate::experiment::Setup)> {
    let mut fields = core::str::from_utf8(bytes)
        .ok()?
        .strip_prefix("LAB RUST1 ")?
        .split(' ');
    let tick = fields.next()?.parse().ok()?;
    let mut v = [0; 17];
    for x in &mut v {
        *x = fields.next()?.parse().ok()?;
    }
    // Velocity or position only, about a zero target.
    if !matches!(v[0], 1 | 2)
        || v[1] != 0
        || v[2] > l::PEAK_MA
        || v[3] > l::SPEED_MRPM
        || v[4] > l::AXIS_MV
        || !within(v[5], l::DURATION_MS)
        || v[6] > l::CURRENT_P_MILLI
        || v[7] > l::CURRENT_I
        || v[8] > l::AXIS_MV
        || v[11] > l::TRAVEL_MDEG
        || v[16] > l::SUSTAINED_MA
    {
        return None;
    }
    let mut cfg = settings(v, [0; 3], None).ok()?;
    let mut extra = [0; 19];
    for x in &mut extra {
        *x = fields.next()?.parse().ok()?;
    }
    if fields.next().is_some() {
        return None;
    }
    cfg.lab = Some(v[11] as f32 * TAU / 360000.);
    Some((
        Command::Run(tick, cfg),
        crate::experiment::Setup::parse(cfg.motion, extra)?,
    ))
}

fn parse_line(bytes: &[u8]) -> Option<Command> {
    let mut fields = core::str::from_utf8(bytes).ok()?.split(' ');
    let stamp = |s: &str| s.parse::<u32>().ok();
    let result = match fields.next()? {
        "PUSH" => Command::Push(
            stamp(fields.next()?)?,
            stamp(fields.next()?)?,
            crate::experiment::Input::new(
                stamp(fields.next()?)?,
                fields.next()?.parse().ok()?,
                fields.next()?.parse().ok()?,
            )?,
        ),
        "INDEX" => {
            let tick = stamp(fields.next()?)?;
            let run = stamp(fields.next()?)?;
            let phase = fields.next()?.parse::<i32>().ok()?;
            if !within(phase, index::PHASE_MDEG) {
                return None;
            }
            Command::Index(tick, run, phase as f32 / 360000. * TAU)
        }
        "SET" => {
            let tick = stamp(fields.next()?)?;
            let run = stamp(fields.next()?)?;
            let mut next = || fields.next()?.parse::<i32>().ok().map(|x| x as f32);
            Command::Set(
                tick,
                run,
                motion::Target {
                    angle: next()? / 360000. * TAU,
                    velocity: next()? / 60000. * TAU,
                    stiffness: next()? / 1000.,
                    damping: next()? / 1000.,
                    feed: next()? / 1000.,
                },
            )
        }
        "STOP" => Command::Stop,
        "KEEP" => Command::Keep(stamp(fields.next()?)?, stamp(fields.next()?)?),
        op @ ("RUN" | "TEST") if fields.next()? == "RUST1" => {
            let tick = stamp(fields.next()?)?;
            if op == "TEST" {
                let mut cfg = Settings::check().ok()?;
                if let Some(extra) = fields.next() {
                    if !matches!(extra, "7" | "8") {
                        return None;
                    }
                    let learning = if extra == "8" {
                        let ms = fields.next()?.parse().ok()?;
                        Some(Parameters::parse(ms, &mut fields)?)
                    } else {
                        None
                    };
                    cfg.motion.goal = Goal::Balance {
                        zero: 0,
                        rehearsal: true,
                        learning,
                        travel: mdeg_rad(if learning.is_some() {
                            learn::TRAVEL_MDEG
                        } else {
                            balance::TRAVEL_MDEG
                        }),
                    };
                    cfg.motion.gain = 0.;
                }
                Command::Check(tick, cfg)
            } else {
                let mut values = [0; 17];
                for slot in &mut values {
                    *slot = fields.next()?.parse().ok()?;
                }
                let mut cycle = [0; 3];
                if matches!(values[0], 7 | 8) {
                    cycle[0] = fields.next()?.parse().ok()?;
                    if stamp(fields.next()?)? != crate::balance_coefficients::DESIGN {
                        return None;
                    }
                } else if values[0] == OSCILLATE {
                    for slot in &mut cycle {
                        *slot = fields.next()?.parse().ok()?;
                    }
                }
                let learning = if values[0] == LEARN {
                    Some(Parameters::parse(values[5], &mut fields)?)
                } else {
                    None
                };
                Command::Run(tick, settings(values, cycle, learning).ok()?)
            }
        }
        _ => return None,
    };
    fields.next().is_none().then_some(result)
}

fn settings(
    v: [i32; 17],
    cycle: [i32; 3],
    learning: Option<Parameters>,
) -> Result<Settings, Fault> {
    let [
        mode,
        goal,
        peak,
        speed,
        q,
        ms,
        kp,
        ki,
        d,
        qe,
        de,
        travel,
        accel,
        response,
        observer,
        gain,
        sustained,
    ] = v;
    if !within(travel, run::TRAVEL_MDEG)
        || !within(qe, run::WARN_Q_MA)
        || !within(de, run::WARN_D_MA)
        || !within(response, run::RESPONSE_MS)
        || !within(observer, run::OBSERVER_HZ)
        || !within(gain, run::LADRC_GAIN_CENTI)
        || (ms != 0 && !within(ms, run::DURATION_MS))
        || !within(speed, run::SPEED_MRPM)
        || !within(accel, run::ACCEL_MRPM_S)
        || !within(peak, run::PEAK_MA)
        || !within(
            sustained,
            [run::SUSTAINED_MA[0], peak.min(run::SUSTAINED_MA[1])],
        )
        || !within(q, run::AXIS_MV)
        || !within(d, run::AXIS_MV)
        || !within(kp, run::CURRENT_P_MILLI)
        || !within(ki, run::CURRENT_I)
    {
        return Err(Fault::Config);
    }
    let rpm = |n: i32| n as f32 / 60000. * TAU;
    let angle = |n: i32| n as f32 / 360000. * TAU;
    let goal = match mode {
        8 if goal == 0
            && peak <= learn::PEAK_MA
            && learning.is_some_and(|p| p.amplitude <= peak)
            && sustained <= learn::SUSTAINED_MA
            && speed <= learn::SPEED_MRPM
            && travel <= learn::TRAVEL_MDEG
            && kp <= learn::CURRENT_P_MILLI
            && ki <= learn::CURRENT_I
            && q.max(d) <= learn::AXIS_MV =>
        {
            Goal::Balance {
                zero: cycle[0],
                learning,
                rehearsal: false,
                travel: angle(travel),
            }
        }
        7 if goal == 0
            && peak <= balance::PEAK_MA
            && sustained <= balance::SUSTAINED_MA
            && ms != 0
            && within(ms, balance::DURATION_MS)
            && travel <= balance::TRAVEL_MDEG
            && kp <= balance::CURRENT_P_MILLI
            && ki <= balance::CURRENT_I
            && q.max(d) <= balance::AXIS_MV =>
        {
            Goal::Balance {
                zero: cycle[0],
                rehearsal: false,
                learning: None,
                travel: angle(travel),
            }
        }
        6 => Goal::Oscillate(crate::oscillation::Cycle {
            span: angle(goal),
            travel: angle(travel),
            sine: cycle[0] > 0,
            periods: [cycle[0].unsigned_abs(), cycle[1] as u32],
            start: cycle[2],
        }),
        5 if within(goal, index::PHASE_MDEG) => Goal::Indexed(motion::Index {
            target: angle(goal),
            travel: angle(travel),
            origin: 0,
        }),
        3 if goal == 0 => Goal::Impedance {
            travel: angle(travel),
        },
        // Fixed-length test with independent low limits.
        4 if goal == 0
            && peak == probe::PEAK_MA
            && sustained <= probe::SUSTAINED_MA
            && speed <= probe::SPEED_MRPM
            && kp <= probe::CURRENT_P_MILLI
            && ki <= probe::CURRENT_I
            && q.max(d) <= probe::AXIS_MV
            && ms == 0 =>
        {
            Goal::Probe
        }
        0 => Goal::Current(goal as f32 / 1000.),
        1 => Goal::Velocity(rpm(goal)),
        2 => Goal::Position {
            target: angle(goal),
            travel: angle(travel),
        },
        _ => return Err(Fault::Config),
    };
    let motion = motion::Config {
        goal,
        peak: peak as f32 / 1000.,
        sustained: sustained as f32 / 1000.,
        max_speed: rpm(speed),
        acceleration: rpm(accel),
        response_ms: response as u32,
        observer_hz: observer as u32,
        gain: gain as f32 / 100.,
    };
    motion::Motion::new(Motor::BENCH, motion)?;
    let foc = current::Config {
        peak: motion.peak,
        volts: current::Dq {
            d: d as f32 / 1000.,
            q: q as f32 / 1000.,
        },
        kp: kp as f32 / 1000.,
        ki: ki as f32,
        // Only calibration supplies the real offsets.
        zero: [f32::NAN; 2],
        electrical_offset: current::Config::PAIRED_OFFSET,
    };
    Ok(Settings {
        lab: None,
        foc: current::Prepared::new(Motor::BENCH, foc)?,
        motion,
        duration: ms as u32 * limits::ticks_per_ms(),
        warnings: [qe, de],
    })
}

impl Settings {
    // fixed: gate-off check: 60 rpm velocity at 200 mA peak, 100 mA sustained
    pub(crate) const CHECK_MOTION: motion::Config = motion::Config {
        goal: Goal::Velocity(TAU),
        peak: 0.2,
        sustained: 0.1,
        max_speed: TAU,
        acceleration: TAU,
        response_ms: 500,
        observer_hz: 10,
        gain: 195.3125,
    };

    fn check() -> Result<Self, Fault> {
        Ok(Self {
            lab: None,
            // Exercise the shifted PWM range on the pins with EN_GATE low.
            foc: current::Prepared::new(
                Motor::BENCH,
                current::Config {
                    volts: current::Dq {
                        d: 0.1,
                        q: current::MAX_AXIS_V,
                    },
                    ..current::Config::SYNTHETIC
                },
            )?,
            // Exercise position control and its independent travel guard
            // during the synthetic half-turn. Never create a Run here.
            motion: motion::Config {
                goal: Goal::Position {
                    target: 0.,
                    travel: TAU,
                },
                ..Self::CHECK_MOTION
            },
            duration: 0,
            warnings: [160, 180],
        })
    }
}
