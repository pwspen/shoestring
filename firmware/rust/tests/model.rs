//! The learned model in the loop: a real load, friction, a free second link
//! and encoder steps, against values that are right, off or upside down.
use xdrive_control::{
    COUNTS, DT, Fault, MOTION_DIV, MOTION_DT, RAD_PER_COUNT,
    model::Motor,
    motion::{Config, Feedback, Goal, Model, Motion},
    physics::{Drag, Load, Turn},
};

const RPM: f32 = std::f32::consts::TAU / 60.;
/// N·m per amp and the fitted terms of the bench pendulum.
const NM_A: f64 = 1.34;
const LOAD: Load<f64> = Load {
    inertia: 0.0437,
    gravity: 0.872,
    coupling: 0.004815,
    link_inertia: 0.003711,
    link_gravity: 0.117565,
    hinge: 0.001,
};
const DRAG: Drag<f64> = Drag {
    sliding: 0.105,
    low_speed: 0.0076,
    transition: 0.029,
    viscous: 0.0364,
};
const BIAS: f64 = 0.006;

/// What the PC sends, with every torque off by `share`.
fn learned(share: f64, start: i32) -> Model {
    let amps = |nm: f64| (nm * share / NM_A) as f32;
    Model::new(
        amps(LOAD.gravity),
        [
            amps(DRAG.sliding),
            amps(DRAG.low_speed),
            DRAG.transition as f32,
            amps(DRAG.viscous),
        ],
        amps(BIAS),
        start,
    )
}

fn config(goal: Goal, model: Model) -> Config {
    Config {
        goal,
        peak: 3.,
        sustained: 1.5,
        max_speed: 60. * RPM,
        acceleration: 100. * RPM,
        initial_speed: 0.,
        response_ms: 500,
        observer_hz: 10,
        gain: (NM_A / LOAD.resting_inertia()) as f32,
        model,
    }
}

struct Run {
    /// Largest and RMS speed error in rpm, or angle error in degrees.
    worst: f64,
    rms: f64,
    /// RMS of what the observer had to find by itself, in A.
    left: f64,
    /// Largest error and spread of the request over the last 2 s.
    end: f64,
    ripple: f64,
}

/// Follow `goal(ms)` in wire units for `seconds` and score all after 0.5 s.
fn follow(cfg: Config, seconds: u32, goal: impl Fn(u32) -> i32) -> Run {
    let ratio = 8.;
    let step = f64::from(RAD_PER_COUNT) / ratio;
    let mut motion = Motion::new(Motor::BENCH, cfg).unwrap();
    let (mut shaft, mut link) = ([Turn {
        angle: 0.,
        speed: 0.,
    }; 2])
        .into();
    let (mut counted, mut request) = (0, 0.);
    let mut out = Run {
        worst: 0.,
        rms: 0.,
        left: 0.,
        end: 0.,
        ripple: 0.,
    };
    let mut held = [f64::MAX, f64::MIN];
    let scored = f64::from(seconds * 1000 - 500);
    for ms in 0..seconds * 1000 {
        for _ in 0..MOTION_DIV {
            // The current loop follows within the step at these rates.
            let torque = f64::from(request) * NM_A - BIAS;
            let push = LOAD.accelerate(shaft, link, torque).0 * LOAD.resting_inertia();
            // Friction holds a still shaft and never reverses a moving one.
            let limit = DRAG.sliding + DRAG.low_speed;
            let drag = if shaft.speed == 0. {
                push.clamp(-limit, limit)
            } else {
                DRAG.torque(shaft.speed)
            };
            let (a, b) = LOAD.accelerate(shaft, link, torque - drag);
            let dt = f64::from(DT);
            let next = shaft.speed + a * dt;
            shaft.speed = if next * shaft.speed < 0. { 0. } else { next };
            link.speed += b * dt;
            shaft.angle += shaft.speed * dt;
            link.angle += link.speed * dt;
        }
        let count = (shaft.angle / step).round() as i32;
        let reference = goal(ms);
        motion.reference(reference).unwrap();
        request = motion
            .step(Feedback {
                counts: count - counted,
                mean_q: request,
                ..Feedback::default()
            })
            .unwrap();
        counted = count;
        if ms < 500 {
            continue;
        }
        let error = match cfg.goal {
            Goal::Velocity(_) => f64::from(reference) / 1000. - shaft.speed / f64::from(RPM),
            _ => f64::from(reference) / 1000. - shaft.angle.to_degrees(),
        };
        let left = motion.residual() / cfg.gain;
        out.worst = out.worst.max(error.abs());
        out.rms += error * error / scored;
        out.left += f64::from(left * left) / scored;
        if ms >= seconds * 1000 - 2000 {
            let q = f64::from(request);
            held = [held[0].min(q), held[1].max(q)];
            out.end = out.end.max(error.abs());
        }
    }
    out.rms = out.rms.sqrt();
    out.left = out.left.sqrt();
    out.ripple = held[1] - held[0];
    out
}

fn sine(amplitude: f64, period: f64) -> impl Fn(u32) -> i32 {
    move |ms| {
        let phase = f64::from(ms) / 1000. * std::f64::consts::TAU / period;
        (1000. * amplitude * phase.sin()).round() as i32
    }
}

const VELOCITY: Goal = Goal::Velocity(0.);
const POSITION: Goal = Goal::Position {
    target: 0.,
    travel: 6.,
};

#[test]
fn a_learned_model_tracks_better_even_when_it_is_off() {
    for (amplitude, period) in [(20., 5.), (10., 2.1)] {
        let score = |model| follow(config(VELOCITY, model), 12, sine(amplitude, period));
        let without = score(Model::NONE);
        for (share, better) in [(1., 6.), (0.8, 4.), (1.2, 4.)] {
            let with = score(learned(share, 0));
            eprintln!(
                "{amplitude} rpm, {share}: {:.3} -> {:.3} rpm, observer {:.0} -> {:.0} mA",
                without.rms,
                with.rms,
                1000. * without.left,
                1000. * with.left
            );
            assert!(with.rms * better < without.rms);
            assert!(with.left * 3. < without.left);
        }
    }
}

#[test]
fn a_wrong_zero_costs_accuracy_and_not_stability() {
    let score = |model| follow(config(VELOCITY, model), 12, sine(20., 5.));
    let without = score(Model::NONE);
    let wrong = score(learned(1., COUNTS * 4));
    assert!(wrong.rms < 2.5 * without.rms, "{} rpm", wrong.rms);
    assert!(wrong.worst < 2.5 * without.worst, "{} rpm", wrong.worst);
}

#[test]
fn holding_against_gravity_does_not_hunt() {
    // 60 degrees out, where friction can hold part of the weight.
    let goal = |ms: u32| if ms < 100 { 0 } else { 60_000 };
    for share in [0., 0.8, 1., 1.3] {
        let model = if share == 0. {
            Model::NONE
        } else {
            learned(share, 0)
        };
        let run = follow(config(POSITION, model), 25, goal);
        assert!(run.end < 0.02, "{share}: {} deg", run.end);
        assert!(run.ripple < 0.02, "{share}: {} A", run.ripple);
    }
}

#[test]
fn the_disturbance_means_the_same_with_and_without_a_model() {
    // One motion seen by two controllers.
    let mut pair = [Model::NONE, learned(1., 0)]
        .map(|model| Motion::new(Motor::BENCH, config(VELOCITY, model)).unwrap());
    let (mut angle, mut counted) = (0_f32, 0);
    let mut largest = 0_f32;
    for ms in 0..6000 {
        let speed = 20. * RPM * (ms as f32 / 1000. * 1.2).sin();
        angle += speed * MOTION_DT;
        let count = (angle * 8. / RAD_PER_COUNT).round() as i32;
        let input = Feedback {
            counts: count - counted,
            mean_q: 0.6 * angle.sin(),
            ..Feedback::default()
        };
        counted = count;
        for motion in &mut pair {
            motion.reference((speed / RPM * 1000.) as i32).unwrap();
            motion.step(input).unwrap();
        }
        let [plain, modeled] = [0, 1].map(|i| pair[i].disturbance());
        largest = largest.max(plain.abs());
        assert!(
            (plain - modeled).abs() < 0.1,
            "{plain} and {modeled} at {ms} ms"
        );
        assert!(pair[0].feed() == 0.);
    }
    assert!(largest > 10.);
}

#[test]
fn a_model_that_cannot_be_right_is_refused() {
    let good = learned(1., 0);
    let mut bad = [good; 6];
    bad[0].drag.transition = 0.;
    bad[1].load.gravity = -0.1;
    bad[2].drag.sliding = f32::NAN;
    bad[3].bias = 8.;
    bad[4].drag.viscous = f32::INFINITY;
    bad[5].drag.low_speed = 7.1;
    for model in bad {
        let motion = Motion::new(Motor::BENCH, config(VELOCITY, model));
        assert!(matches!(motion, Err(Fault::Config)));
    }
}

#[test]
fn observer_can_cancel_a_wrong_model_larger_than_the_peak() {
    // The fitted load is absent. The encoder stays still and the measured
    // current is zero, so the modeled bias must disappear from the demand.
    let mut cfg = config(VELOCITY, Model::NONE);
    cfg.model.bias = 0.8;
    cfg.peak = 0.2;
    cfg.sustained = 0.1;
    let mut motion = Motion::new(Motor::BENCH, cfg).unwrap();
    let mut request = 0.;
    for _ in 0..500 {
        request = motion.step(Feedback::default()).unwrap();
        assert!(request.abs() <= cfg.peak);
    }
    assert!(request.abs() < 0.001, "{request}");
}
