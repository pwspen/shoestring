//! Quantized two-shunt PMSM plant with one tick of PWM preload delay.
use xdrive_control::{
    DT, Fault, HZ, RAD_PER_COUNT,
    current::{self, Dq, Foc, Rotation, Sample},
    model::Motor,
    motion::{Config, Feedback, Goal, Motion, Window},
    protection::{Exposure, Guard},
};

fn settings(goal: Goal) -> Config {
    Config {
        goal,
        peak: 0.5,
        hold: 0.2,
        max_speed: 1.5,
        acceleration: 3.,
        response_ms: 400,
        observer_hz: 12,
        gain: 148.,
    }
}
fn tube() -> Motor {
    // 76 g centered tube, transverse to shaft, 500 mm long, 32/30 mm OD/ID.
    Motor {
        load_inertia: 0.076 * (0.5 * 0.5 / 12. + (0.016 * 0.016 + 0.015 * 0.015) / 4.),
        ..Motor::BENCH
    }
}
#[test]
fn units_and_explicit_gain() {
    assert!((tube().gain().unwrap() - 149.).abs() < 0.1);
    for gain in [0., -148., f32::NAN, f32::INFINITY] {
        let c = Config {
            gain,
            ..settings(Goal::Velocity(1.))
        };
        assert!(matches!(Motion::new(tube(), c), Err(Fault::Config)));
    }
    let mut c = settings(Goal::Current(-0.1));
    c.gain = 0.;
    let mut torque = Motion::new(tube(), c).unwrap();
    assert_eq!(torque.step(Feedback::default()), Ok(-0.004));
}
#[test]
fn speed_and_travel_limits() {
    let mut m = Motion::new(
        tube(),
        settings(Goal::Position {
            target: 0.001,
            travel: 0.002,
        }),
    )
    .unwrap();
    assert_eq!(
        m.step(Feedback {
            counts: 42,
            ..Feedback::default()
        }),
        Err(Fault::Travel)
    );
    for counts in [-142, 142, i32::MIN] {
        assert_eq!(
            m.step(Feedback {
                counts,
                ..Feedback::default()
            }),
            Err(Fault::Speed)
        );
    }
}
fn run(goal: Goal, motor: Motor, stalled: bool) -> (f32, f32, f32) {
    let c = settings(goal);
    let mut motion = Motion::new(motor, c).unwrap();
    let cfg = current::Config {
        peak: c.peak,
        volts: Dq { d: 2., q: 2. },
        ..current::Config::SYNTHETIC
    };
    let mut foc = Foc::new(motor, cfg).unwrap();
    let mut guard = Guard::default();
    let mut heat = Exposure::default();
    let mut angle: f32 = 0.;
    let mut speed: f32 = 0.;
    let mut i = Dq::default();
    let mut voltage = Dq::default();
    let mut request = 0.;
    let mut window = Window::new(0).unwrap();
    let mut noise = 99u32;
    let mut adc = |amps: f32| {
        noise = noise.wrapping_mul(1664525).wrapping_add(1013904223);
        (2048. + amps * (4095. * 0.04 / 3.3) + (noise >> 16) as f32 / 65536. - 0.5).round() as u16
    };
    for tick in 0..HZ * 3 {
        let rotor_rad = angle * motor.ratio;
        let rotor = (-(rotor_rad / RAD_PER_COUNT).round() as i32 & 16383) as u16;
        let rot = Rotation::new(rotor_rad * f32::from(motor.pairs) - cfg.electrical_offset);
        let [_, b, c_phase] = rot.phases(i);
        let sample = Sample {
            rotor,
            b: adc(b),
            c: adc(c_phase),
            bus: 1567,
        };
        let out = foc.step(sample, request).unwrap();
        guard
            .sample(&mut heat, c.hold, request, out.current)
            .unwrap();
        assert!(out.duty.iter().all(|n| (1320..=2880).contains(n)));
        if let Some(frame) = window.sample(rotor, &out, heat.fraction()).unwrap() {
            request = motion.step(frame).unwrap();
            assert!(request.abs() <= c.peak);
        }
        i = motor.predict(i, voltage, speed * motor.ratio);
        voltage = out.applied;
        if stalled && tick < HZ / 2 {
            if tick == HZ / 2 - 1 {
                assert!(motion.blocked());
                assert!(request.abs() < 0.1);
            }
        } else {
            let load = if tick > HZ { 0.08 } else { 0. };
            speed += DT * (motor.output_nm_per_a * i.q - load - 0.01 * speed) / motor.inertia();
            angle += speed * DT;
            assert!(speed.abs() < 1.75, "tick {tick}, {speed}");
        }
    }
    (angle, speed, motion.disturbance())
}
#[test]
fn velocity_after_block_release_and_load_step() {
    for motor in [Motor::BENCH, tube()] {
        let (_, speed, disturbance) = run(Goal::Velocity(0.8), motor, true);
        assert!((speed - 0.8).abs() < 0.05, "{speed}");
        assert!((disturbance + 0.088 * 148.).abs() < 1.5, "{disturbance}");
    }
}
#[test]
fn position_with_load_and_noise() {
    let (angle, speed, _) = run(
        Goal::Position {
            target: -0.3,
            travel: 0.5,
        },
        tube(),
        false,
    );
    assert!((angle + 0.3).abs() < 0.005, "{angle}");
    assert!(speed.abs() < 0.03, "{speed}");
}
#[test]
fn saturated_q_rail_bounds_current_request() {
    let mut m = Motion::new(tube(), settings(Goal::Velocity(0.8))).unwrap();
    let request = m.step(Feedback::default()).unwrap();
    for _ in 0..50 {
        let next = m
            .step(Feedback {
                mean_q: request * 0.5,
                rail_samples: 20,
                ..Feedback::default()
            })
            .unwrap();
        assert!(next <= request);
    }
}

#[test]
fn continuous_board_rehearsal_crosses_output_wrap() {
    use xdrive_control::rehearsal::{self, Rehearsal};
    let mut motion = rehearsal::controller().unwrap();
    let mut rehearsal = Rehearsal::new().unwrap();
    let mut request = 0.;
    let mut frames = 0;
    let mut displacement = 0;
    let mut clipped = false;
    for _ in 0..HZ * 2 {
        let (rotor, out) = rehearsal.current(request).unwrap();
        clipped |= out.q_margin == 0.;
        if let Some(frame) = rehearsal.observe(request, rotor, &out).unwrap() {
            frames += 1;
            displacement += frame.counts;
            request = motion.step(frame).unwrap();
            assert!(request.abs() <= 0.2);
        }
    }
    assert!(clipped);
    assert_eq!(frames, 2000);
    assert_eq!(displacement, 2 * 8 * 16384);
    assert!((motion.speed() - std::f32::consts::TAU).abs() < 0.01);
}
