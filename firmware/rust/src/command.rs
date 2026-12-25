//! Integer USB commands. Parse and validate before publishing to the ADC.
use crate::{
    Fault, current,
    limits::{self, protection, within},
    model::Motor,
    motion::{self, Goal},
    protocol::{model, run, scale, set},
};
use core::f32::consts::TAU;

const POSITIVE: [i32; 2] = [1, i32::MAX];

#[derive(Clone, Copy)]
pub struct Settings {
    pub(crate) path: Option<crate::trajectory::Plan>,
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
    Set(u32, u32, motion::Target),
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

pub fn parse(bytes: &[u8]) -> Command {
    parse_line(bytes).unwrap_or(Command::Invalid)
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
                if let Some(p) = path {
                    // Every formula mode shares the position check.
                    if p.mode > 2 {
                        return None;
                    }
                    cfg.path = path;
                }
                Command::Check(tick, cfg)
            } else {
                let values: [i32; run::LEN] = read(&mut fields)?;
                let mode = values[run::MODE];
                let mut cfg = settings(values, read(&mut fields)?).ok()?;
                if let Some(p) = path {
                    let fits = match mode {
                        0 => p.peak <= values[run::PEAK],
                        1 => p.peak <= values[run::SPEED].min(limits::motion::SPEED_TRIP_MRPM),
                        2 => p.peak < values[run::TRAVEL],
                        _ => false,
                    };
                    // Duration 0 repeats the plan.
                    let looped = values[run::DURATION] == 0;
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

fn settings(v: [i32; run::LEN], learned: [i32; model::LEN]) -> Result<Settings, Fault> {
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
    let (accel, response, observer, sustained) = (
        v[run::RAMP],
        v[run::RESPONSE],
        v[run::OBSERVER],
        v[run::SUSTAINED],
    );
    let gain = learned[model::B0];
    let value = |field: usize, units: f32| learned[field] as f32 / units;
    // Hardware protections only. Everything else needs to be positive.
    let duration = u32::try_from(ms)
        .ok()
        .and_then(|ms| ms.checked_mul(limits::ticks_per_ms()));
    if ![travel, qe, de, response, observer, speed, accel, kp]
        .iter()
        .all(|&x| within(x, POSITIVE))
        || gain < 0
        || (gain == 0 && learned != [0; model::LEN])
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
        3 if goal == 0 => Goal::Impedance {
            travel: angle(travel),
        },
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
        gain: value(model::B0, scale::B0),
        model: if gain == 0 {
            motion::Model::NONE
        } else {
            motion::Model::new(
                value(model::GRAVITY, scale::GRAVITY),
                [
                    value(model::SLIDING, scale::SLIDING),
                    value(model::LOW_SPEED, scale::LOW_SPEED),
                    value(model::TRANSITION, scale::TRANSITION),
                    value(model::VISCOUS, scale::VISCOUS),
                ],
                value(model::OFFSET, scale::OFFSET),
                learned[model::DOWN],
            )
        },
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
        // Small, but takes the time of a full model.
        model: motion::Model::new(0.01, [0.01, 0.01, 0.1, 0.001], 0.001, 0),
    };

    fn check() -> Result<Self, Fault> {
        Ok(Self {
            path: None,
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
