//! Quantized two-shunt PMSM plant with one tick of PWM preload delay.
use xdrive_control::{
    DT, Fault, HZ, MOTION_DT, RAD_PER_COUNT,
    current::{self, Dq, Foc, Rotation, Sample},
    limits,
    model::Motor,
    motion::{Config, Feedback, Goal, Model, Motion, Window},
    protection::{Exposure, Guard},
};

const RPM: f32 = std::f32::consts::TAU / 60.;
const SLEW: f32 = limits::milli(limits::motion::SLEW_MA_PER_MS);

fn settings(goal: Goal) -> Config {
    Config {
        goal,
        peak: 0.5,
        sustained: 0.2,
        max_speed: 1.5,
        acceleration: 3.,
        response_ms: 400,
        initial_speed: 0.,
        observer_hz: 12,
        gain: 148.,
        model: Model::NONE,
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
    assert_eq!(torque.step(Feedback::default()), Ok(-SLEW));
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
    let trip = limits::window_counts();
    for counts in [-trip, trip, i32::MIN] {
        assert_eq!(
            m.step(Feedback {
                counts,
                ..Feedback::default()
            }),
            Err(Fault::Speed)
        );
    }
}

struct Trial {
    angle: f32,
    speed: f32,
    disturbance: f32,
    release_current: f32,
    peak_speed: f32,
    final_error: f32,
    speed_interventions: u32,
}

fn run(c: Config, motor: Motor, release: u32, load: f32) -> Trial {
    let cfg = current::Config {
        peak: c.peak,
        volts: Dq { d: 2., q: 2. },
        ..current::Config::SYNTHETIC
    };
    simulate(c, motor, cfg, release, load, 0.)
}

fn simulate(
    c: Config,
    motor: Motor,
    cfg: current::Config,
    release: u32,
    load: f32,
    static_friction: f32,
) -> Trial {
    let mut motion = Motion::new(motor, c).unwrap();
    let mut foc = Foc::new(motor, cfg).unwrap();
    let mut guard = Guard::default();
    let mut heat = Exposure::default();
    let mut angle: f32 = 0.;
    let mut speed: f32 = 0.;
    let mut i = Dq::default();
    let mut duty = [2100; 3];
    let mut request = 0.;
    let mut window = Window::new(0).unwrap();
    let mut noise = 99u32;
    let mut adc = |amps: f32| {
        noise = noise.wrapping_mul(1664525).wrapping_add(1013904223);
        (2048. + amps * (4095. * 0.04 / 3.3) + (noise >> 16) as f32 / 65536. - 0.5).round() as u16
    };
    let mut rotor = 0;
    let mut peak_speed = 0_f32;
    let mut release_current = 0.;
    let mut final_error = 0_f32;
    let mut speed_interventions = 0;
    for tick in 0..release + HZ * 6 {
        let rotor_rad = angle * motor.ratio;
        if foc.needs_angle() {
            rotor = (-(rotor_rad / RAD_PER_COUNT).round() as i32 & 16383) as u16;
        }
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
            .sample(&mut heat, c.sustained, request, out.current)
            .unwrap();
        assert!(out.duty.iter().all(|n| (1320..=2880).contains(n)));
        if let Some(frame) = window.sample(rotor, &out, heat.fraction()).unwrap() {
            let previous = request;
            request = motion.step(frame).unwrap();
            if motion.constraints() & 16 != 0 {
                speed_interventions += 1;
                assert!((request - previous).abs() <= 0.400001);
                assert!(request * previous >= 0. && request.abs() <= previous.abs());
            } else {
                assert!((request - previous).abs() <= SLEW + 1e-6);
            }
            assert!(request.abs() <= c.peak);
        }
        let voltage =
            rot.park(duty.map(|x| (x as f32 - 2100.) * (1567. * 3.3 * 19. / 4095.) / 4200.));
        i = motor.predict(i, voltage, speed * motor.ratio);
        if out.updated {
            duty = out.duty;
        }
        if tick < release {
            release_current = request;
        } else {
            let load = if tick > release + HZ / 2 { load } else { 0. };
            let torque = motor.output_nm_per_a * i.q - load - 0.01 * speed;
            // Static friction holds at rest. Sliding friction is half as
            // large and cannot reverse the shaft in a single integration step.
            if speed != 0. || torque.abs() > static_friction {
                speed += DT * torque / motor.inertia();
                let drop = 0.5 * static_friction * DT / motor.inertia();
                speed -= speed.clamp(-drop, drop);
            }
            if tick >= release + HZ * 4 {
                final_error = final_error.max((speed - motion.ramp()).abs());
            }
            angle += speed * DT;
            peak_speed = peak_speed.max(speed.abs());
        }
    }
    Trial {
        angle,
        speed,
        disturbance: motion.disturbance(),
        release_current,
        peak_speed,
        final_error,
        speed_interventions,
    }
}

#[test]
fn encoder_jitter_keeps_the_current_but_a_runaway_cuts_it() {
    // A held load at 10 rpm, whose 1 ms speeds alternate 2 rpm either way.
    let count = RAD_PER_COUNT / tube().ratio / MOTION_DT / RPM;
    let [slow, fast] = [8., 12.].map(|rpm| (rpm / count).round() as i32);
    let mut motion = Motion::new(tube(), settings(Goal::Velocity(10. * RPM))).unwrap();
    let mut q = 0.;
    let mut feed = |counts, load: f32| {
        let next = motion
            .step(Feedback {
                counts,
                mean_q: load,
                ..Feedback::default()
            })
            .unwrap();
        let change = next - q;
        q = next;
        (q, change, motion.constraints() & 16 != 0)
    };
    for ms in 0..3000 {
        let (q, change, cut) = feed(if ms % 2 == 0 { fast } else { slow }, 0.3);
        assert!(!cut && change.abs() <= SLEW + 1e-6, "cut at {ms} ms");
        assert!(ms < 1000 || q > 0.2, "{q} A at {ms} ms");
    }
    let (_, change, cut) = feed((20. / count).round() as i32, 0.3);
    assert!(cut && change < -0.1);
}

#[test]
fn velocity_after_release_and_load_step() {
    for motor in [Motor::BENCH, tube()] {
        for sign in [-1., 1.] {
            let c = settings(Goal::Velocity(sign * 0.8));
            let result = run(c, motor, HZ / 2, sign * 0.08);
            assert_eq!(result.release_current, sign * c.peak);
            // The overspeed guard allows 10 rpm, then the current has to fall.
            assert!(result.peak_speed < 0.8 + 8.5 * RPM);
            assert!((result.speed - sign * 0.8).abs() < 0.05);
            assert!((result.disturbance + sign * 0.088 * 148.).abs() < 1.5);
        }
    }
}

#[test]
fn bench_ramp_after_a_long_stall() {
    for sign in [-1., 1.] {
        let c = Config {
            peak: 0.2,
            sustained: 0.1,
            max_speed: 60. * RPM,
            acceleration: RPM,
            response_ms: 500,
            initial_speed: 0.,
            observer_hz: 10,
            gain: 145.,
            model: Model::NONE,
            goal: Goal::Velocity(sign * 5. * RPM),
        };
        let result = run(c, tube(), HZ * 6, 0.);
        assert!(result.release_current * sign > c.sustained);
        assert!(
            result.peak_speed < 11.5 * RPM,
            "peak {} rpm",
            result.peak_speed / RPM
        );
        assert!((result.speed - sign * 5. * RPM).abs() < 0.02);
    }
}

#[test]
fn thermal_derating_is_independent_of_speed_and_goal() {
    for goal in [
        Goal::Velocity(0.8),
        Goal::Position {
            target: 0.3,
            travel: 0.5,
        },
        Goal::Current(0.5),
    ] {
        let mut c = settings(goal);
        if matches!(goal, Goal::Current(_)) {
            c.gain = 0.;
        }
        let mut motion = Motion::new(tube(), c).unwrap();
        let mut q = 0.;
        for ms in 0..1000 {
            if ms == 500 {
                assert_eq!(q, c.peak);
            }
            let next = motion
                .step(Feedback {
                    mean_q: q,
                    heat: if ms >= 500 { 0.8 } else { 0. },
                    ..Feedback::default()
                })
                .unwrap();
            assert!((next - q).abs() <= SLEW + 1e-6);
            assert_eq!(motion.constraints() & 4, 0);
            assert_eq!(motion.constraints() & 8 != 0, ms >= 500);
            q = next;
        }
        assert_eq!(q, 0.9 * c.sustained);
    }
}

#[test]
fn ramp_runs_on_time_and_breakaway_keeps_torque() {
    for sign in [-1., 1.] {
        let c = bench_velocity(sign * 9.63);
        let mut motion = Motion::new(tube(), c).unwrap();
        let mut q = 0.;
        for ms in 1..=2500 {
            // Synthetic breakaway near the first recorded burst. The raw
            // speed exceeds the moving reference but is below the goal.
            let burst = (675..=680).contains(&ms);
            let next = motion
                .step(Feedback {
                    counts: if burst { 7 * sign as i32 } else { 0 },
                    mean_q: q,
                    ..Feedback::default()
                })
                .unwrap();
            if ms == 675 {
                assert!(q * sign > 0.1);
                assert!(motion.ramp().abs() < 7. * RAD_PER_COUNT / tube().ratio / MOTION_DT);
            }
            assert_eq!(motion.constraints() & 16, 0);
            assert!((next - q).abs() <= SLEW + 1e-6);
            q = next;
            let expected = sign * (ms as f32 * MOTION_DT * 4.327).min(9.63);
            assert!((motion.ramp() / RPM - expected).abs() < 0.001);
        }
    }
}

fn bench_velocity(rpm: f32) -> Config {
    Config {
        goal: Goal::Velocity(rpm * RPM),
        peak: 3.,
        sustained: 3.,
        max_speed: 60. * RPM,
        acceleration: 4.327 * RPM,
        response_ms: 500,
        initial_speed: 0.,
        observer_hz: 10,
        gain: 145.,
        model: Model::NONE,
    }
}

fn bench_pi() -> current::Config {
    current::Config {
        peak: 3.,
        volts: Dq { d: 3., q: 3. },
        kp: 0.5,
        ki: 1000.,
        ..current::Config::SYNTHETIC
    }
}

#[test]
fn breakaway_and_steady_tracking_with_friction() {
    for motor in [tube(), Motor::BENCH] {
        for rpm in [-9.63, 9.63, 1.] {
            let result = simulate(bench_velocity(rpm), motor, bench_pi(), 0, 0., 0.2);
            eprintln!(
                "{rpm} rpm reached {:.3} rpm peak, worst steady error {:.3} rpm, {} speed interventions",
                result.peak_speed / RPM,
                result.final_error / RPM,
                result.speed_interventions
            );
            assert!((result.speed / RPM - rpm).abs() < 0.1);
            assert!(result.final_error < 0.1 * RPM);
            if rpm.abs() == 9.63 {
                assert_eq!(result.speed_interventions, 0);
            }
        }
    }
}

#[test]
fn high_current_stall_release_can_overshoot() {
    for motor in [tube(), Motor::BENCH] {
        for rpm in [-9.63, 9.63] {
            let c = bench_velocity(rpm);
            let result = simulate(c, motor, bench_pi(), HZ * 6, 0., 0.);
            eprintln!(
                "{rpm} rpm after 3 A stall reached {:.3} rpm",
                result.peak_speed / RPM
            );
            assert_eq!(result.release_current, c.peak * rpm.signum());
            assert!(result.speed_interventions > 0);
            // Regression bound on this simulation, not a hardware guarantee.
            assert!(result.peak_speed < 36. * RPM);
            assert!((result.speed / RPM - rpm).abs() < 0.1);
            assert!(result.final_error < 0.1 * RPM);
        }
    }
}

#[test]
fn absolute_speed_limit_still_sheds_outward_current() {
    for sign in [-1., 1.] {
        let mut motion = Motion::new(tube(), settings(Goal::Velocity(sign * 0.8))).unwrap();
        let mut q = 0.;
        for _ in 0..1000 {
            q = motion
                .step(Feedback {
                    mean_q: q,
                    ..Feedback::default()
                })
                .unwrap();
        }
        assert_eq!(q, sign * 0.5);
        for expected in [0.1, 0.] {
            q = motion
                .step(Feedback {
                    counts: 36 * sign as i32,
                    mean_q: q,
                    ..Feedback::default()
                })
                .unwrap();
            assert_ne!(motion.constraints() & 16, 0);
            assert!((q - sign * expected).abs() < 1e-6);
        }
    }
}

#[test]
fn position_with_load_and_noise() {
    let result = run(
        settings(Goal::Position {
            target: -0.3,
            travel: 0.5,
        }),
        tube(),
        0,
        0.08,
    );
    assert!((result.angle + 0.3).abs() < 0.005);
    assert!(result.speed.abs() < 0.03);
    assert!(result.peak_speed < 1.75);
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
    assert!((m.ramp() - 51. * 0.003).abs() < 1e-6);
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
    // The last carrier holds the angle acquired 50 us before the wrap.
    assert_eq!(displacement, 2 * 8 * 16384 - 7);
    assert!((motion.speed() - std::f32::consts::TAU).abs() < 0.01);
}

#[test]
fn paired_current_steps_with_motor_uncertainty_and_rotating_pwm() {
    // Exercise the saved position gains and dashboard defaults. These
    // brackets are sensitivity cases, not measured motor tolerances.
    for resistance in [0.25, 0.35, 0.5] {
        for l in [150e-6, 225e-6, 330e-6] {
            for rpm in [-50., 0., 50.] {
                for (kp, ki) in [(0.5, 1000.), (0.55, 1150.)] {
                    current_steps(resistance, l, rpm, kp, ki);
                }
            }
        }
    }
}

fn current_steps(resistance: f32, l: f32, rpm: f32, kp: f32, ki: f32) {
    let motor = Motor {
        resistance,
        inductance: Dq { d: l, q: l },
        ..Motor::BENCH
    };
    let cfg = current::Config {
        kp,
        ki,
        volts: Dq { d: 1., q: 5. },
        ..bench_pi()
    };
    let mut foc = Foc::new(motor, cfg).unwrap();
    let mut heat = Exposure::default();
    let mut guard = Guard::default();
    let mut rotor = 0;
    let mut angle = 0.;
    let mut i = Dq::default();
    let mut duty = [2100; 3];
    let adc = |x: f32| (2048. + x * 4095. * 0.04 / 3.3).round() as u16;
    for k in 0..6000 {
        let speed = rpm * RPM * motor.ratio * (k as f32 / 4000.).min(1.);
        let rotation = Rotation::new(angle * motor.pairs as f32 - cfg.electrical_offset);
        if foc.needs_angle() {
            rotor = (-(angle / RAD_PER_COUNT).round() as i32 & 16383) as u16;
        }
        let [_, b, c] = rotation.phases(i);
        let target = match k {
            0..4000 => 0.,
            4000..5000 => 0.4,
            _ => -0.4,
        };
        let out = foc
            .step(
                Sample {
                    rotor,
                    b: adc(b),
                    c: adc(c),
                    bus: 1564,
                },
                target,
            )
            .unwrap();
        guard.sample(&mut heat, 3., target, out.current).unwrap();
        // Prior compares act for this carrier. Hold the phase voltages
        // in the stator frame, not the rotating d/q frame.
        let volts = rotation.park(duty.map(|x| (x as f32 - 2100.) * 24. / 4200.));
        i = motor.predict(i, volts, speed);
        if out.updated {
            duty = out.duty;
        }
        angle += speed * DT;
        if k >= 4000 && k % 1000 >= 800 {
            assert!(
                (i.q - target).abs() < 0.08 && i.d.abs() < 0.08,
                "R={resistance}, L={l}, {rpm} rpm, gains {kp}/{ki}, k={k}: {i:?}"
            );
        }
    }
}
