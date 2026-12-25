//! Integer USB commands. Parse and validate before publishing to the ADC.
use crate::{
    Fault, current,
    learning::Parameters,
    limits::{self, probe, protection, within},
    model::Motor,
    motion::{self, Goal},
    protocol::{indexed, oscillate, pendulum, push, run, set},
};
use core::f32::consts::TAU;

const INDEXED: i32 = 5; // unit: wire mode number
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
    pub(crate) path: Option<crate::trajectory::Plan>,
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

/// The next N integers as T, or None if any is missing or does not fit T.
pub(crate) fn read<T: TryFrom<i64> + Copy + Default, const N: usize>(
    fields: &mut core::str::Split<'_, char>,
) -> Option<[T; N]> {
    let mut out = [T::default(); N];
    for slot in &mut out {
        *slot = T::try_from(fields.next()?.parse::<i64>().ok()?).ok()?;
    }
    Some(out)
}

/// Fields that follow [run] for some modes, in protocol.toml order.
#[derive(Clone, Copy)]
enum Extra {
    None,
    Pendulum(i32),
    Indexed(i32),
    Oscillate([i32; oscillate::LEN]),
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
    let v: [i32; run::LEN] = read(&mut fields)?;
    // Velocity or position only, about a zero target.
    if !matches!(v[run::MODE], 1 | 2) || v[run::GOAL] != 0 {
        return None;
    }
    let mut cfg = settings(v, Extra::None, None).ok()?;
    let extra = read(&mut fields)?;
    if fields.next().is_some() {
        return None;
    }
    cfg.lab = Some(v[run::TRAVEL] as f32 * TAU / 360000.);
    Some((
        Command::Run(tick, cfg),
        crate::experiment::Setup::parse(cfg.motion, extra)?,
    ))
}

fn parse_line(bytes: &[u8]) -> Option<Command> {
    parse_fields(core::str::from_utf8(bytes).ok()?.split(' '), None)
}

pub(crate) fn planned(
    fields: core::str::Split<'_, char>,
    path: crate::trajectory::Plan,
) -> Option<Command> {
    parse_fields(fields, Some(path))
}

fn parse_fields(
    mut fields: core::str::Split<'_, char>,
    path: Option<crate::trajectory::Plan>,
) -> Option<Command> {
    let stamp = |s: &str| s.parse::<u32>().ok();
    let verb = fields.next()?;
    if path.is_some() && !matches!(verb, "RUN" | "TEST") {
        return None;
    }
    let result = match verb {
        "PUSH" => {
            let (tick, run) = (stamp(fields.next()?)?, stamp(fields.next()?)?);
            let p: [i64; push::LEN] = read(&mut fields)?;
            Command::Push(
                tick,
                run,
                crate::experiment::Input::new(
                    p[push::ID].try_into().ok()?,
                    p[push::KIND].try_into().ok()?,
                    p[push::STRENGTH].try_into().ok()?,
                )?,
            )
        }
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
            let t: [i32; set::LEN] = read(&mut fields)?;
            let f = |i: usize| t[i] as f32;
            Command::Set(
                tick,
                run,
                motion::Target {
                    angle: f(set::ANGLE) / 360000. * TAU,
                    velocity: f(set::VELOCITY) / 60000. * TAU,
                    stiffness: f(set::STIFFNESS) / 1000.,
                    damping: f(set::DAMPING) / 1000.,
                    feed: f(set::BIAS) / 1000.,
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
                    if learning.is_none() && !crate::balance_coefficients::SWING_READY {
                        return None;
                    }
                    cfg.motion.goal = Goal::Balance {
                        zero: 0,
                        rehearsal: true,
                        learning,
                        travel: REHEARSAL_TRAVEL,
                    };
                    cfg.motion.gain = 0.;
                }
                if let Some(p) = path {
                    match (p.mode, cfg.motion.goal) {
                        (0..=2, Goal::Position { .. }) => (),
                        (
                            8,
                            Goal::Balance {
                                learning: Some(params),
                                ..
                            },
                        ) if params.duration == p.duration as i32 => (),
                        _ => return None,
                    }
                    cfg.path = path;
                }
                Command::Check(tick, cfg)
            } else {
                let values: [i32; run::LEN] = read(&mut fields)?;
                let mode = values[run::MODE];
                let extra = if matches!(mode, 7 | 8) {
                    let p: [i64; pendulum::LEN] = read(&mut fields)?;
                    if p[pendulum::DESIGN] != i64::from(crate::balance_coefficients::DESIGN) {
                        return None;
                    }
                    Extra::Pendulum(p[pendulum::ZERO].try_into().ok()?)
                } else if mode == INDEXED {
                    let fields: [i32; indexed::LEN] = read(&mut fields)?;
                    Extra::Indexed(fields[indexed::REFERENCE_MDEG])
                } else if mode == OSCILLATE {
                    Extra::Oscillate(read(&mut fields)?)
                } else {
                    Extra::None
                };
                let learning = if mode == LEARN {
                    Some(Parameters::parse(values[run::DURATION], &mut fields)?)
                } else {
                    None
                };
                let mut cfg = settings(values, extra, learning).ok()?;
                if let Some(p) = path {
                    let fits = match mode {
                        0 | 8 => p.peak <= values[run::PEAK],
                        1 => p.peak <= values[run::SPEED].min(limits::motion::SPEED_TRIP_MRPM),
                        2 => p.peak < values[run::TRAVEL],
                        _ => false,
                    };
                    // Duration 0 repeats the plan. Learn needs its fixed length.
                    let looped = mode != LEARN && values[run::DURATION] == 0;
                    if !fits
                        || p.mode != mode as u32
                        || !(looped || p.duration == values[run::DURATION] as u32)
                        || values[run::GOAL] != 0
                    {
                        return None;
                    }
                    cfg.path = path;
                }
                Command::Run(tick, cfg)
            }
        }
        _ => return None,
    };
    fields.next().is_none().then_some(result)
}

fn settings(
    v: [i32; run::LEN],
    extra: Extra,
    learning: Option<Parameters>,
) -> Result<Settings, Fault> {
    let (mode, goal, peak, speed, q, ms) = (
        v[run::MODE],
        v[run::GOAL],
        v[run::PEAK],
        v[run::SPEED],
        v[run::Q_VOLTAGE],
        v[run::DURATION],
    );
    let (kp, ki, d, qe, de, travel) = (
        v[run::CURRENT_P],
        v[run::CURRENT_I],
        v[run::D_VOLTAGE],
        v[run::Q_WARNING],
        v[run::D_WARNING],
        v[run::TRAVEL],
    );
    let (accel, response, observer, gain, sustained) = (
        v[run::RAMP],
        v[run::RESPONSE],
        v[run::OBSERVER],
        v[run::B0],
        v[run::SUSTAINED],
    );
    let zero = match extra {
        Extra::Pendulum(zero) => zero,
        _ => 0,
    };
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
            zero,
            learning,
            rehearsal: false,
            travel: angle(travel),
        },
        7 if goal == 0
            && crate::balance_coefficients::SWING_READY
            && ms == crate::balance_coefficients::RUN_MS as i32 =>
        {
            Goal::Balance {
                zero,
                rehearsal: false,
                learning: None,
                travel: angle(travel),
            }
        }
        6 => {
            let Extra::Oscillate(c) = extra else {
                return Err(Fault::Config);
            };
            let period = c[oscillate::PERIOD];
            Goal::Oscillate(crate::oscillation::Cycle {
                span: angle(goal),
                offset: 0.,
                travel: angle(travel),
                sine: period > 0,
                periods: [
                    period.unsigned_abs(),
                    u32::try_from(c[oscillate::SECOND_PERIOD]).map_err(|_| Fault::Config)?,
                ],
                start: c[oscillate::START],
            })
        }
        INDEXED if (-HALF_TURN_MDEG..HALF_TURN_MDEG).contains(&goal) => {
            let Extra::Indexed(reference) = extra else {
                return Err(Fault::Config);
            };
            if reference.unsigned_abs() > (2 * HALF_TURN_MDEG) as u32 {
                return Err(Fault::Config);
            }
            Goal::Indexed(motion::Index::new(
                angle(goal),
                angle(travel),
                angle(reference),
            ))
        }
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
        initial_speed: 0.,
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
        path: None,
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
        initial_speed: 0.,
        observer_hz: 10,
        gain: 195.3125,
    };

    fn check() -> Result<Self, Fault> {
        Ok(Self {
            path: None,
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
