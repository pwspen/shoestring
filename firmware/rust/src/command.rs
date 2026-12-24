//! Integer USB commands. Parse and validate before publishing to the ADC.
use crate::{
    Fault, current,
    learning::Parameters,
    limits::{self, probe, protection, within},
    model::Motor,
    motion::{self, Goal},
};
use core::f32::consts::TAU;

const OSCILLATE: i32 = 6; // unit: wire mode number
const LEARN: i32 = 8; // unit: wire mode number
// Snap phases live in one output turn centered on zero.
const HALF_TURN_MDEG: i32 = 180_000; // unit: half an output turn
// The gate-off rehearsal's simulated pendulum capture angle.
const REHEARSAL_TRAVEL: f32 = TAU / 12.; // unit: 30°
const POSITIVE: [i32; 2] = [1, i32::MAX];

/// The probe's largest level must fit inside the run's peak current.
const fn probe_level() -> i32 {
    let mut i = 0;
    let mut most = 0;
    while i < probe::LEVELS_MA.len() {
        let level = probe::LEVELS_MA[i].abs();
        if level > most {
            most = level;
        }
        i += 1;
    }
    most
}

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
    if !matches!(v[0], 1 | 2) || v[1] != 0 {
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
            if !(-HALF_TURN_MDEG..HALF_TURN_MDEG).contains(&phase) {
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
                        travel: REHEARSAL_TRAVEL,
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
    // Hardware protections only. Everything else needs to be positive.
    let duration = u32::try_from(ms)
        .ok()
        .and_then(|ms| ms.checked_mul(limits::ticks_per_ms()));
    if ![travel, qe, de, response, observer, speed, accel, kp]
        .iter()
        .all(|&x| within(x, POSITIVE))
        || gain < 0
        || ki < 0
        || duration.is_none()
        || !within(peak, [1, protection::MAX_CURRENT_MA])
        || !within(sustained, [1, peak])
        || !within(q, [1, protection::MAX_AXIS_MV])
        || !within(d, [1, protection::MAX_AXIS_MV])
    {
        return Err(Fault::Config);
    }
    let rpm = |n: i32| n as f32 / 60000. * TAU;
    let angle = |n: i32| n as f32 / 360000. * TAU;
    let goal = match mode {
        8 if goal == 0 && learning.is_some() => Goal::Balance {
            zero: cycle[0],
            learning,
            rehearsal: false,
            travel: angle(travel),
        },
        7 if goal == 0 => Goal::Balance {
            zero: cycle[0],
            rehearsal: false,
            learning: None,
            travel: angle(travel),
        },
        6 => Goal::Oscillate(crate::oscillation::Cycle {
            span: angle(goal),
            travel: angle(travel),
            sine: cycle[0] > 0,
            periods: [cycle[0].unsigned_abs(), cycle[1] as u32],
            start: cycle[2],
        }),
        5 if (-HALF_TURN_MDEG..HALF_TURN_MDEG).contains(&goal) => Goal::Indexed(motion::Index {
            target: angle(goal),
            travel: angle(travel),
            origin: 0,
        }),
        3 if goal == 0 => Goal::Impedance {
            travel: angle(travel),
        },
        // Fixed-length test. The peak must cover its levels.
        4 if goal == 0 && ms == 0 && peak >= probe_level() => Goal::Probe,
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
        duration: duration.ok_or(Fault::Config)?,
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
