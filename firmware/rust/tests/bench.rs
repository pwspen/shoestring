use xdrive_control::{
    Fault, HZ,
    bench::{Bench, Phase, Report},
    command::{Command, parse},
    current::Sample,
    driver::Calibration,
    limits,
    model::Motor,
    motion::Motion,
    telemetry::Snapshot,
    timing,
};

const SLEW: f32 = limits::milli(limits::motion::SLEW_MA_PER_MS);
const REPLIES: [u16; 13] = [
    0xffff, 0, 0x805, 0x1400, 0x1800, 0, 0, 0, 0x180c, 0x1010, 0x805, 0x180c, 0,
];
const SAMPLE: Sample = Sample {
    b: 1999,
    c: 1961,
    bus: 1564,
    rotor: 1,
};
const BYPASS: &str = "0 0 0 0 0 0 0 0";
const TRACK: &str = "14900 0 0 0 0 1000000 0 0";
const RUN: &str = "RUN RUST1 50001 1 250 200 60000 480 0 550 1150 480 160 180 10000 5968 500 10 100 14900 0 0 0 0 1000000 0 0";

fn tick(b: &mut Bench, sample: Sample, cmd: Option<Command>, request: f32) -> Result<(), Fault> {
    b.step(b.report.tick.wrapping_add(1), sample, cmd.as_ref(), request)
        .map(|_| ())
}
fn wait(b: &mut Bench) {
    for _ in 0..HZ {
        tick(b, SAMPLE, None, 0.).unwrap();
    }
    assert!(b.report.ready);
}
fn finish_restart(b: &mut Bench, sample: Sample) {
    for i in 0..2448 {
        assert_eq!(b.report.phase, Phase::Pause);
        assert!(!b.report.phase.gate() && !b.report.phase.pwm());
        assert!(!b.report.checked && !b.report.ready);
        assert_eq!(b.restart_stage(), (i == 0).then_some(1));
        assert!(b.driver_command().is_none());
        assert!(
            b.step(b.report.tick + 1, sample, None, 0.)
                .unwrap()
                .is_none()
        );
    }
    assert_eq!(b.report.phase, Phase::Restart);
    assert_eq!(b.restart_stage(), Some(2));
    assert!(b.report.phase.pwm() && !b.report.phase.gate());
    assert!(!b.report.checked);
    assert!(
        b.step(b.report.tick + 1, sample, None, 0.)
            .unwrap()
            .is_none()
    );
    assert_eq!(b.report.phase, Phase::Idle);
    assert!(b.report.checked);
}

fn checked() -> Bench {
    let mut b = Bench::default();
    wait(&mut b);
    tick(&mut b, SAMPLE, Some(parse(b"TEST RUST1 20000")), 0.).unwrap();
    let mut control = None;
    let mut q = 0.;
    let mut windows = 0;
    let mut lowest = [u16::MAX; 3];
    for k in 1..=10000 {
        assert_eq!(b.report.phase, Phase::Test);
        assert!(!b.report.phase.gate());
        b.saw_high = true;
        if let Some(update) = b.step(20001 + k, SAMPLE, None, q).unwrap() {
            assert_eq!(update.duty.is_some(), k % 2 == 0);
            if let Some(duty) = update.duty {
                assert!(duty.iter().all(|d| (169..=2879).contains(d)));
                for (low, count) in lowest.iter_mut().zip(duty) {
                    *low = (*low).min(count);
                }
            }
            if let Some(w) = update.window {
                if let Some(c) = b.take_motion_config().copied() {
                    control = Some(Motion::new(Motor::BENCH, c).unwrap());
                }
                q = control.as_mut().unwrap().step(w).unwrap();
                windows += 1;
            }
        }
    }
    assert_eq!(windows, 499);
    assert_eq!(lowest, [169; 3]);
    finish_restart(&mut b, SAMPLE);
    assert_eq!(b.report.phase, Phase::Idle);
    assert!(b.report.checked);
    // Preserve command stamps in the existing lease and wrap tests.
    for _ in 2449..HZ {
        tick(&mut b, SAMPLE, None, 0.).unwrap();
    }
    b
}
fn start(cmd: &str) -> Bench {
    let mut b = checked();
    tick(&mut b, SAMPLE, Some(parse(cmd.as_bytes())), 0.).unwrap();
    assert_eq!(b.report.phase, Phase::Offsets);
    b
}
fn drive(cmd: &str) -> Bench {
    let mut b = start(cmd);
    calibrate(&mut b);
    b
}
fn calibrate(b: &mut Bench) {
    coast(b, 0).unwrap();
    assert_eq!(b.report.phase, Phase::Drive);
}

// Signed output counts per 50 µs. Model the missing encoder frames during
// driver setup, including the full displacement on the next acquisition.
fn coast(b: &mut Bench, rate: i32) -> Result<(), Fault> {
    let mut index = 0;
    let start = i32::from(b.report.rotor);
    for k in 1..=2448 {
        assert!(!b.report.phase.pwm());
        assert!(b.report.phase.gate());
        let rotor = if b.driver_command().is_some() {
            assert_eq!(k as usize, 240 + index);
            b.driver_reply(REPLIES[index])?;
            index += 1;
            b.report.rotor
        } else {
            ((start - rate * k) & 16383) as u16
        };
        tick(b, Sample { rotor, ..SAMPLE }, None, 0.)?;
    }
    assert_eq!(index, 13);
    Ok(())
}

#[test]
fn moving_check_run_release_and_immediate_restart() {
    let mut b = Bench::default();
    let mut sample = SAMPLE;
    tick(&mut b, sample, None, 0.).unwrap();
    for _ in 0..200 {
        sample.rotor = sample.rotor.wrapping_sub(2) & 16383;
        tick(&mut b, sample, None, 0.).unwrap();
        assert!(b.report.ready);
    }
    assert!(b.report.speed > 1.);
    tick(&mut b, sample, Some(parse(b"TEST RUST1 201")), 0.).unwrap();
    for _ in 0..10000 {
        assert_eq!(b.report.phase, Phase::Test);
        assert!(!b.report.phase.gate());
        b.saw_high = true;
        if b.needs_angle() {
            sample.rotor = sample.rotor.wrapping_sub(4) & 16383;
        }
        tick(&mut b, sample, None, 0.).unwrap();
    }
    finish_restart(&mut b, sample);
    assert!(b.report.checked);
    assert_eq!(b.report.position, 20400);
    for _ in 0..2 {
        sample.rotor = sample.rotor.wrapping_sub(2) & 16383;
        tick(&mut b, sample, None, 0.).unwrap();
        assert!(b.report.ready && b.report.checked);
        // The load hangs down 1000 counts into the travel since power-up.
        let run = RUN.replace("50001", &b.report.tick.to_string());
        let cmd = parse(
            run.replace(TRACK, "14900 1000 500000 120000 5000 20000 30000 -10000")
                .as_bytes(),
        );
        tick(&mut b, sample, Some(cmd), 0.).unwrap();
        coast(&mut b, 2).unwrap();
        assert_eq!(b.report.phase, Phase::Drive);
        assert_eq!(b.report.position, 0);
        assert_eq!(b.report.warnings, 0);
        let speed = 40000. * std::f32::consts::TAU / 131072.;
        assert!((b.report.speed - speed).abs() < 0.001);
        sample.rotor = b.report.rotor;
        for k in 1..=20 {
            sample.rotor = sample.rotor.wrapping_sub(2) & 16383;
            let u = b
                .step(b.report.tick + 1, sample, None, 0.)
                .unwrap()
                .unwrap();
            if k == 20 {
                let w = u.window.unwrap();
                let cfg = b.take_motion_config().copied().unwrap();
                assert_eq!(cfg.model.turned, b.report.drive_origin - 1000);
                assert_eq!(cfg.model.load.gravity, 0.5);
                assert_eq!(cfg.model.drag.sliding, 0.12);
                assert_eq!(cfg.model.drag.low_speed, 0.005);
                assert_eq!(cfg.model.drag.transition, 0.02);
                assert_eq!(cfg.model.drag.viscous, 0.03);
                assert_eq!(cfg.model.bias, -0.01);
                let mut motion = Motion::new(Motor::BENCH, cfg).unwrap();
                assert!((motion.speed() - speed).abs() < 0.001);
                assert!((motion.ramp() - speed).abs() < 0.001);
                motion.step(w).unwrap();
                assert!(motion.disturbance().abs() < 0.01);
            }
        }
        for k in 0..60 {
            sample.rotor = sample.rotor.wrapping_sub(2) & 16383;
            tick(&mut b, sample, (k == 0).then_some(Command::Stop), 0.).unwrap();
            if b.report.phase == Phase::Idle {
                break;
            }
        }
        assert_eq!(b.report.phase, Phase::Idle);
    }
}

#[test]
fn moving_offsets_preserve_protections_and_stop() {
    let mut b = start(RUN);
    let fast = limits::window_counts() / xdrive_control::MOTION_DIV as i32 + 1;
    assert_eq!(coast(&mut b, -fast), Err(Fault::Speed));
    assert!(!b.report.phase.pwm());
    let mut b = start(STREAM);
    assert_eq!(coast(&mut b, 1), Err(Fault::Speed));
    assert!(!b.report.phase.pwm());
    let mut b = start(RUN);
    for rotor in 2..100 {
        tick(&mut b, Sample { rotor, ..SAMPLE }, None, 0.).unwrap();
    }
    tick(
        &mut b,
        Sample {
            rotor: 100,
            ..SAMPLE
        },
        Some(Command::Stop),
        0.,
    )
    .unwrap();
    assert_eq!(b.report.phase, Phase::Idle);
    assert!(!b.report.phase.gate());
}

#[test]
fn check_setup_is_separate_from_the_first_current_sample() {
    let mut b = Bench::default();
    wait(&mut b);
    // Replay the 138-tick age at the observed LATE fault.
    let test = parse(b"TEST RUST1 86596");
    assert!(b.step(86734, SAMPLE, Some(&test), 0.).unwrap().is_none());
    assert_eq!(b.report.run, 86596);
    assert_eq!(b.report.phase, Phase::Test);
    assert!(!b.report.phase.gate());
    assert!(!b.report.checked);
    let first = b.step(86735, SAMPLE, None, 0.).unwrap().unwrap();
    assert!(first.duty.is_none());
    assert!(first.window.is_none());
    tick(&mut b, SAMPLE, Some(Command::Stop), 0.).unwrap();
    assert_eq!(b.report.phase, Phase::Idle);
    assert!(!b.report.checked);
}

#[test]
fn drive_starts_with_measured_offsets_and_fresh_integrators() {
    let mut b = drive(RUN);
    // SAMPLE is also the calibration input. Using the synthetic 2048
    // offsets or retaining Check's current PI state would fail here.
    let first = b
        .step(b.report.tick + 1, SAMPLE, None, 0.)
        .unwrap()
        .unwrap();
    assert!(first.duty.is_none());
    assert_eq!(b.report.current.d, 0.);
    assert_eq!(b.report.current.q, 0.);
    assert_eq!(b.report.voltage.d, 0.);
    assert_eq!(b.report.voltage.q, 0.);
}

#[test]
fn check_required_and_never_queued() {
    let mut b = Bench::default();
    tick(&mut b, SAMPLE, None, 0.).unwrap();
    assert!(b.report.ready);
    let run = RUN.replace("50001", "1");
    assert_eq!(
        tick(&mut b, SAMPLE, Some(parse(run.as_bytes())), 0.),
        Err(Fault::Unchecked)
    );
    let mut b = Bench::default();
    wait(&mut b);
    tick(&mut b, SAMPLE, Some(parse(b"TEST RUST1 20000")), 0.).unwrap();
    for _ in 0..9999 {
        tick(&mut b, SAMPLE, None, 0.).unwrap();
    }
    assert_eq!(tick(&mut b, SAMPLE, None, 0.), Err(Fault::NoHigh));
    assert!(!b.report.checked);
}

#[test]
fn only_verified_driver_and_quiet_offsets_pass() {
    for bad in 1..13 {
        let mut d = Calibration::default();
        for (k, word) in REPLIES.into_iter().enumerate() {
            if k == bad {
                assert_eq!(d.verify(word ^ 0x4000), Err(Fault::Gain));
                break;
            }
            d.verify(word).unwrap();
        }
        assert_eq!(d.sample([1999, 1961]), Err(Fault::Gain));
    }
    for (pair, fault) in [
        ([1791, 1961], Fault::Offset),
        ([1999, 2000], Fault::Noise),
        ([2032, 1961], Fault::Offset),
    ] {
        let mut d = Calibration::default();
        for word in REPLIES {
            d.verify(word).unwrap();
        }
        d.sample([1999, 1961]).unwrap();
        let result = (1..2048).try_for_each(|_| d.sample(pair).map(|_| ()));
        assert_eq!(result, Err(fault));
    }
    let mut b = start(RUN);
    assert_eq!(
        tick(
            &mut b,
            Sample {
                rotor: 18,
                ..SAMPLE
            },
            None,
            0.
        ),
        Err(Fault::Encoder)
    );
    let mut b = start(RUN);
    tick(&mut b, SAMPLE, Some(Command::Stop), 0.).unwrap();
    assert_eq!(b.report.phase, Phase::Idle);
}

#[test]
fn measured_window_wrap_and_release() {
    let mut b = drive(RUN);
    let input = Sample {
        b: 2004,
        rotor: 16383,
        ..SAMPLE
    };
    for _ in 0..19 {
        tick(&mut b, input, None, 0.).unwrap();
    }
    let update = b.step(b.report.tick + 1, input, None, 0.).unwrap().unwrap();
    let w = update.window.unwrap();
    let cfg = b.take_motion_config().copied();
    assert_eq!(w.counts, 2);
    assert!(w.mean_q.abs() > 0.001);
    let mut motion = Motion::new(Motor::BENCH, cfg.unwrap()).unwrap();
    assert!(motion.step(w).unwrap().abs() <= SLEW);
    assert_ne!(motion.disturbance(), 0.);
    tick(&mut b, SAMPLE, None, 0.1).unwrap();
    tick(&mut b, SAMPLE, Some(Command::Stop), 0.2).unwrap();
    assert_eq!(b.report.phase, Phase::Stopping);
    for _ in 0..50 {
        let q = b.report.request;
        tick(&mut b, SAMPLE, None, 0.2).unwrap();
        assert!(b.report.request <= q);
    }
    assert_eq!(b.report.phase, Phase::Idle);
    assert!(b.report.ready);
}

#[test]
fn lease_expiry_replay_and_independent_trips() {
    for (cmd, f) in [
        (Command::Keep(52440, 1), Fault::Command),
        (Command::Keep(50001, 50001), Fault::Command),
        (Command::Invalid, Fault::Command),
        (parse(b"TEST RUST1 52440"), Fault::Command),
    ] {
        let mut b = drive(RUN);
        assert_eq!(tick(&mut b, SAMPLE, Some(cmd), 0.), Err(f));
    }
    let mut b = drive(RUN);
    tick(&mut b, SAMPLE, Some(Command::Keep(52440, 50001)), 0.).unwrap();
    while b.report.tick < 56439 {
        tick(&mut b, SAMPLE, None, 0.).unwrap();
    }
    assert_eq!(
        tick(&mut b, SAMPLE, Some(Command::Keep(56400, 50001)), 0.),
        Err(Fault::Timeout)
    );
    for (input, f) in [
        (
            Sample {
                bus: 1700,
                ..SAMPLE
            },
            Fault::Bus,
        ),
        (Sample { b: 2100, ..SAMPLE }, Fault::Phase),
        (
            Sample {
                rotor: 16,
                ..SAMPLE
            },
            Fault::Encoder,
        ),
    ] {
        let mut b = drive(RUN);
        assert_eq!(tick(&mut b, input, None, 0.), Err(f));
    }
}

#[test]
fn strict_protocol_and_report() {
    for s in [
        // Hardware ceilings and positive settings only.
        RUN.replace("480 0", "9691 0"),
        RUN.replace("480 160", "9691 160"),
        RUN.replace("550 1150", "0 0"),
        RUN.replace("550 1150", "10 -1"),
        RUN.replace("14900", "0"),
        RUN.replace("500 10 100", "500 0 100"),
        RUN.replace("200 60000", "7001 60000"),
        RUN.replace("200 60000", "200 0"),
        RUN.replace("10 100 14900", "10 201 14900"),
        // A model with friction that never reverses, too much weight or push.
        RUN.replace("1000000", "0"),
        RUN.replace("14900 0 0", "14900 0 7000001"),
        RUN.replace("14900 0 0 0", "14900 0 0 -1"),
        RUN.replace("1 250", "0 250"),
        RUN.replace("1 250", "0 100").replace("14900", "0"),
        RUN.replace("1 250", "2 10000"),
        RUN.replace("RUST1", "UNKNOWN"),
        RUN.replace("10000", "-2147483648"),
        format!("{RUN} 0"),
    ] {
        assert!(matches!(parse(s.as_bytes()), Command::Invalid), "{s}");
    }
    for s in [
        RUN.to_string(),
        RUN.replace("480", "9690"),
        RUN.replace("550 1150", "10 0"),
        RUN.replace("550 1150", "100000 10000"),
        RUN.replace("550 1150", "9 0"),
        RUN.replace("550 1150", "100001 10001"),
        RUN.replace("500 10 100", "500 11 100"),
        RUN.replace("200 60000", "49 60000")
            .replace("10 100 14900", "10 40 14900"),
        RUN.replace("200 60000", "7000 90000")
            .replace("10000 5968", "720000 90000"),
        RUN.replace("1 250", "2 -1000"),
        RUN.replace("1 250", "0 -100").replace(TRACK, BYPASS),
    ] {
        assert!(matches!(parse(s.as_bytes()), Command::Run(..)), "{s}");
    }
    let frame = Snapshot {
        sample: Report {
            tick: 50001,
            ready: true,
            checked: true,
            rotor: 1,
            bus: 1564,
            thresholds: [160, 180],
            ..Report::default()
        },
        worst: 5600,
        off: true,
        ..Snapshot::default()
    };
    let mut line = String::new();
    frame.write(&mut line).unwrap();
    assert_eq!(
        line,
        format!("{} REF 0 0\n", include_str!("rust1.txt").trim_end())
    );
}

#[test]
fn read_keeps_the_fault_tick() {
    let mut snapshot = Snapshot {
        sample: Report {
            tick: 1660164,
            run: 1659763,
            phase: Phase::Test,
            ..Report::default()
        },
        worst: 7709,
        ..Snapshot::default()
    };
    let render = |s: &Snapshot| {
        let mut line = String::new();
        s.write(&mut line).unwrap();
        line
    };
    let first = render(&snapshot);
    assert_eq!(first.split_whitespace().count(), 26);
    assert!(first.starts_with("RUST1 1660164 1 "));
    snapshot.sample.phase = Phase::Halt;
    snapshot.worst = 8001;
    snapshot.off = true;
    snapshot.fault = Fault::Late as u32 + 1;
    let fault = render(&snapshot);
    assert!(fault.starts_with("RUST1 1660164 5 "));
    assert!(fault.contains(" 8001 1659763 "));
    assert!(fault.ends_with(" 1 17\n"));
}

#[test]
fn wraps_ticks_without_extending_the_lease() {
    let mut b = checked();
    let stamp = u32::MAX - 100;
    let run = parse(RUN.replace("50001", &stamp.to_string()).as_bytes());
    b.step(stamp + 1, SAMPLE, Some(&run), 0.).unwrap();
    b.step(3, SAMPLE, Some(&Command::Keep(2, stamp)), 0.)
        .unwrap();
    assert!(matches!(
        b.step(7, SAMPLE, Some(&Command::Keep(2, stamp)), 0.),
        Err(Fault::Command)
    ));
    assert!(matches!(
        b.step(4002, SAMPLE, None, 0.),
        Err(Fault::Timeout)
    ));
}

#[test]
fn position_and_speed_guards_also_apply_during_release() {
    let position = RUN.replace("1 250", "2 50").replace("10000", "100");
    let mut b = drive(&position);
    for i in 1..=4 {
        tick(
            &mut b,
            Sample {
                rotor: 1 + i * 9,
                ..SAMPLE
            },
            Some(Command::Stop),
            0.,
        )
        .unwrap();
    }
    assert_eq!(
        tick(
            &mut b,
            Sample {
                rotor: 38,
                ..SAMPLE
            },
            None,
            0.
        ),
        Err(Fault::Travel)
    );
    let torque = RUN
        .replace("1 250", "0 -50")
        .replace(TRACK, BYPASS)
        .replace("60000", "100");
    let mut b = drive(&torque);
    for i in 1..20 {
        tick(
            &mut b,
            Sample {
                rotor: 1 + i,
                ..SAMPLE
            },
            Some(Command::Stop),
            0.,
        )
        .unwrap();
    }
    assert_eq!(
        tick(
            &mut b,
            Sample {
                rotor: 21,
                ..SAMPLE
            },
            None,
            0.
        ),
        Err(Fault::Speed)
    );
}

#[test]
fn timed_run_still_needs_hold_and_releases() {
    let mut b = drive(&RUN.replace("480 0 550", "480 100 550"));
    let run = b.report.run;
    let renewal = Command::Keep(b.report.tick, run);
    tick(&mut b, SAMPLE, Some(renewal), 0.).unwrap();
    for _ in 1..2000 {
        tick(&mut b, SAMPLE, None, 0.).unwrap();
    }
    assert_eq!(b.report.phase, Phase::Drive);
    tick(&mut b, SAMPLE, None, 0.).unwrap();
    assert_eq!(b.report.phase, Phase::Stopping);
    for _ in 1..40 {
        tick(&mut b, SAMPLE, None, 0.).unwrap();
    }
    assert_eq!(b.report.phase, Phase::Idle);
}

const STREAM: &str =
    "RUN RUST1 50001 3 0 200 3000 480 0 550 1150 480 160 180 10000 5968 500 10 100 0 0 0 0 0 0 0 0";
#[test]
fn live_setpoints_cross_windows_without_restarting_the_controller() {
    let mut b = drive(STREAM);
    let mut controller = None;
    let mut q = 0.;
    for window in 0..8 {
        let feed = if window < 4 { 100 } else { -100 };
        let set = format!("SET {} 50001 0 0 500 50 {feed}", b.report.tick);
        let mut command = Some(parse(set.as_bytes()));
        for _ in 0..20 {
            let u = b
                .step(b.report.tick + 1, SAMPLE, command.take().as_ref(), q)
                .unwrap()
                .unwrap();
            if let Some(w) = u.window {
                if let Some(c) = b.take_motion_config().copied() {
                    assert!(controller.is_none());
                    controller = Some(Motion::new(Motor::BENCH, c).unwrap());
                }
                let m = controller.as_mut().unwrap();
                m.set_target(b.take_target().unwrap()).unwrap();
                q = m.step(w).unwrap();
                assert_eq!(m.disturbance(), 0.);
            }
        }
        assert!(
            (q - SLEW * (if window < 4 { window + 1 } else { 7 - window }) as f32).abs() < 1e-6
        );
    }
    tick(&mut b, SAMPLE, Some(Command::Stop), q).unwrap();
    assert_eq!(b.report.phase, Phase::Stopping);
}

#[test]
fn impedance_updates_are_bound_to_the_run_and_lease() {
    for (command, expected) in [
        ("SET 52450 50001 0 0 0 0 100", Fault::Command),
        ("SET 52460 50000 0 0 0 0 100", Fault::Command),
        ("KEEP 52460 50001", Fault::Command),
        ("SET 52460 50001 0 0 0", Fault::Command),
    ] {
        let mut b = drive(STREAM);
        tick(
            &mut b,
            SAMPLE,
            Some(parse(b"SET 52450 50001 0 0 0 0 100")),
            0.,
        )
        .unwrap();
        b.report.tick = 52461;
        assert_eq!(
            tick(&mut b, SAMPLE, Some(parse(command.as_bytes())), 0.),
            Err(expected)
        );
    }
    let mut b = drive(STREAM);
    tick(
        &mut b,
        SAMPLE,
        Some(parse(b"SET 52450 50001 0 0 0 0 100")),
        0.,
    )
    .unwrap();
    assert!(matches!(
        b.step(56450, SAMPLE, None, 0.),
        Err(Fault::Timeout)
    ));
    let mut b = drive(RUN);
    assert_eq!(
        tick(
            &mut b,
            SAMPLE,
            Some(parse(b"SET 52450 50001 0 0 0 0 100")),
            0.
        ),
        Err(Fault::Command)
    );
}

#[test]
fn spring_and_damper_use_relative_output_motion_and_validate_limits() {
    use xdrive_control::motion::{Feedback, Target};
    let mut b = drive(STREAM);
    for _ in 0..19 {
        tick(&mut b, SAMPLE, None, 0.).unwrap();
    }
    b.step(b.report.tick + 1, SAMPLE, None, 0.)
        .unwrap()
        .unwrap()
        .window
        .unwrap();
    let cfg = b.take_motion_config().copied().unwrap();
    let mut m = Motion::new(Motor::BENCH, cfg).unwrap();
    for t in [
        Target {
            angle: 0.18,
            ..Target::default()
        },
        Target {
            feed: 0.201,
            ..Target::default()
        },
        Target {
            velocity: 0.32,
            ..Target::default()
        },
        Target {
            damping: f32::INFINITY,
            ..Target::default()
        },
        Target {
            stiffness: f32::NAN,
            ..Target::default()
        },
    ] {
        assert_eq!(m.set_target(t), Err(Fault::Command));
    }
    m.set_target(Target {
        angle: 0.001,
        stiffness: 1.,
        damping: 0.1,
        velocity: 0.01,
        feed: 0.001,
    })
    .unwrap();
    assert!((m.step(Feedback::default()).unwrap() - 0.003).abs() < 1e-6);
    let x = core::f32::consts::TAU / 131072.;
    let demand = m
        .step(Feedback {
            counts: 1,
            ..Feedback::default()
        })
        .unwrap();
    assert!((demand - (0.003 - x - 0.1 * x * 125.)).abs() < 1e-6);
}

#[path = "../board/slot.rs"]
mod slot;

#[test]
fn command_stays_reserved_until_the_carrier_finishes_reading_it() {
    let slot = slot::Slot::new();
    assert!(slot.send(Command::Keep(42, 1)));
    slot.take_with(|cmd| {
        assert!(!slot.empty());
        assert!(slot.take().is_none());
        assert!(!slot.send(Command::Invalid));
        assert!(matches!(cmd, Some(Command::Keep(42, 1))));
    });
    assert!(slot.empty());
    assert!(slot.send(Command::Stop));
    assert!(matches!(slot.take(), Some(Command::Stop)));
}

#[test]
fn pending_snapshot_cannot_be_overwritten_or_read_mid_copy() {
    let slot = slot::Slot::new();
    let mut report = Report {
        tick: 41,
        ..Report::default()
    };
    assert!(slot.send_with(|| {
        assert!(slot.take().is_none());
        assert!(!slot.send(Snapshot::default()));
        Snapshot {
            sample: report,
            ..Snapshot::default()
        }
    }));
    report.tick += 1;
    assert!(!slot.send_with(|| panic!("slot still full")));
    assert_eq!(slot.take().unwrap().sample.tick, 41);
    assert!(slot.empty());
    assert!(slot.send(Snapshot {
        sample: report,
        ..Snapshot::default()
    }));
    assert_eq!(slot.take().unwrap().sample.tick, 42);
}

#[test]
fn position_start_pairs_carriers_with_live_keep_and_release() {
    // Exercise a KEEP on a feedback boundary as well as between windows.
    let mut b = drive(
        "RUN RUST1 50001 2 500 3000 50000 5000 0 500 1000 1000 160 180 10000 5968 500 10 3000 14900 0 0 0 0 1000000 0 0",
    );
    let mut frames = 0;
    let mut motion = None;
    let mut q = 0.;
    for k in 1..=4000 {
        assert_eq!(b.needs_angle(), k % 2 == 1);
        let keep = (k % 799 == 1).then_some(Command::Keep(b.report.tick, 50001));
        let input = Sample {
            b: 2001,
            c: 1962,
            ..SAMPLE
        };
        let update = b
            .step(b.report.tick + 1, input, keep.as_ref(), q)
            .unwrap()
            .unwrap();
        assert_eq!(update.duty.is_some(), k % 2 == 0);
        assert_eq!(update.window.is_some(), k % 20 == 0);
        if let Some(feedback) = update.window {
            let setup = b.take_motion_config().copied();
            assert_eq!(setup.is_some(), frames == 0);
            if let Some(cfg) = setup {
                motion = Some(Motion::new(Motor::BENCH, cfg).unwrap());
            }
            q = motion.as_mut().unwrap().step(feedback).unwrap();
            frames += 1;
        }
    }
    assert_eq!(frames, 200);
    assert_eq!(b.report.phase, Phase::Drive);
    for k in 0..600 {
        tick(&mut b, SAMPLE, (k == 0).then_some(Command::Stop), q).unwrap();
        if b.report.phase == Phase::Idle {
            break;
        }
    }
    assert_eq!(b.report.phase, Phase::Idle);
}

#[test]
fn brake_hysteresis_is_only_for_powered_motion_and_release() {
    let mut b = drive(RUN);
    for (adc, pulse) in [
        (1632, false),
        (1633, true),
        (1632, true),
        (1601, true),
        (1600, false),
        (1601, false),
        (1698, true),
    ] {
        assert_eq!(b.brake(adc), pulse);
        tick(&mut b, Sample { bus: adc, ..SAMPLE }, None, 0.).unwrap();
    }
    tick(
        &mut b,
        Sample {
            bus: 1620,
            ..SAMPLE
        },
        Some(Command::Stop),
        0.,
    )
    .unwrap();
    assert_eq!(b.report.phase, Phase::Stopping);
    assert!(b.brake(1620));
    for phase in [
        Phase::Idle,
        Phase::Test,
        Phase::Pause,
        Phase::Restart,
        Phase::Offsets,
        Phase::Halt,
    ] {
        b.report.phase = phase;
        assert!(!b.brake(1698), "{phase:?}");
        b.report.phase = Phase::Drive;
        assert!(!b.brake(1620));
        assert!(b.brake(1633));
    }
}

#[test]
fn brake_cannot_override_a_bus_trip() {
    for bus in [1371, 1699] {
        let mut b = drive(RUN);
        assert!(b.brake(1698));
        assert!(!b.brake(bus));
        assert_eq!(
            tick(&mut b, Sample { bus, ..SAMPLE }, None, 0.),
            Err(Fault::Bus)
        );
    }
}

#[test]
fn regenerated_energy_on_an_ideal_mini_bus() {
    // C25..27 alone, a non-sinking supply and 50 ms of constant regeneration.
    // Account for the energy returned each carrier and the RC discharge.
    let capacitance = 204.7e-6;
    let pulse_s = f64::from(timing::BRAKE_TICKS - timing::BRAKE_COMPARE) / 84e6;
    let simulate = |watts: f64, connected: bool| -> Result<f64, Fault> {
        let mut b = drive(RUN);
        let mut volts = 24.0_f64;
        let mut peak = volts;
        for _ in 0..1000 {
            let bus = (volts * 4095. / (3.3 * 19.)).round() as u16;
            let pulse = b.brake(bus);
            tick(&mut b, Sample { bus, ..SAMPLE }, None, 0.)?;
            if pulse && connected {
                volts *= (-pulse_s / (2. * capacitance)).exp();
            }
            volts = (volts * volts + 2. * watts / (capacitance * f64::from(HZ))).sqrt();
            peak = peak.max(volts);
        }
        Ok(peak)
    };
    assert!((25.0..25.1).contains(&simulate(3., true).unwrap()));
    assert_eq!(simulate(3., false), Err(Fault::Bus));
    assert_eq!(simulate(20., true), Err(Fault::Bus));
}

#[test]
fn both_carriers_enforce_shunts_bus_commands_and_stop() {
    for second in [false, true] {
        for (sample, cmd, error) in [
            (Sample { b: 2100, ..SAMPLE }, None, Fault::Phase),
            (Sample { bus: 0, ..SAMPLE }, None, Fault::Bus),
            (SAMPLE, Some(Command::Invalid), Fault::Command),
        ] {
            let mut b = drive(RUN);
            if second {
                tick(&mut b, SAMPLE, None, 0.).unwrap();
            }
            assert_eq!(tick(&mut b, sample, cmd, 0.), Err(error));
        }
        let mut b = drive(RUN);
        if second {
            tick(&mut b, SAMPLE, None, 0.).unwrap();
        }
        tick(&mut b, SAMPLE, Some(Command::Stop), 0.2).unwrap();
        assert_eq!(b.report.phase, Phase::Stopping);
        assert_eq!(b.report.request, 0.);
    }
}

#[test]
fn teach_tracks_turns_and_a_jump_clears_the_check() {
    let mut b = checked();
    let mut sample = SAMPLE;
    for _ in 0..20000 {
        sample.rotor = sample.rotor.wrapping_sub(8) & 16383;
        tick(&mut b, sample, None, 0.).unwrap();
    }
    assert_eq!(b.report.teach, 160000);
    assert_eq!(b.report.epoch, 0);
    assert!(b.report.ready);
    sample.rotor += 50;
    tick(&mut b, sample, None, 0.).unwrap();
    assert!(!b.report.checked);
    assert_eq!(b.report.epoch, 1);
}

#[test]
fn drive_reports_coast_origin_and_keeps_tracking_after_start() {
    let mut b = start(RUN);
    coast(&mut b, 1).unwrap();
    let rotor = b.report.rotor - 1;
    tick(&mut b, Sample { rotor, ..SAMPLE }, None, 0.).unwrap();
    assert_eq!(b.report.drive_origin, 2448);
    assert_eq!(b.report.teach, 2449);
    let mut line = String::new();
    Snapshot {
        sample: b.report,
        ..Snapshot::default()
    }
    .write(&mut line)
    .unwrap();
    assert!(line.ends_with(" REF 0 2448\n"));
}

#[test]
fn finite_profiles_are_bound_to_the_gate_check_and_mechanical_clock() {
    use xdrive_control::trajectory::Upload;
    // Signed little-endian [100, -100, 0], CRC from Python zlib.crc32.
    let mut upload = Upload::default();
    upload.append(b"0 6400");
    let test = b"0 3 1 1806272030 TEST RUST1 20000";
    assert!(upload.command(test).is_none());
    upload.append(b"1 9cff0000");
    assert!(
        upload
            .command(b"0 3 1 1806272031 TEST RUST1 20000")
            .is_none()
    );
    assert!(upload.command(b"0 3 1 1806272030 STOP").is_none());
    for mode in [0, 1, 2] {
        let model = if mode == 0 { BYPASS } else { TRACK };
        let header = format!("{mode} 3 1 1806272030");
        let run = format!(
            "{header} RUN RUST1 50001 {mode} 0 200 60000 480 3 550 1150 480 160 180 10000 5968 500 10 100 {model}"
        );
        assert!(
            upload
                .command(run.replace("480 3 550", "480 4 550").as_bytes())
                .is_none()
        );
        assert!(
            upload
                .command(
                    run.replace("3 1 1806272030", "3 1000 1806272030")
                        .as_bytes()
                )
                .is_none()
        );
        let cmd = upload.command(run.as_bytes()).unwrap();
        let mut wrong = checked();
        assert_eq!(
            tick(&mut wrong, SAMPLE, Some(cmd), 0.),
            Err(Fault::Unchecked)
        );
        let mut b = Bench::default();
        wait(&mut b);
        let cmd_check = upload
            .command(format!("{header} TEST RUST1 20000").as_bytes())
            .unwrap();
        tick(&mut b, SAMPLE, Some(cmd_check), 0.).unwrap();
        for _ in 0..10000 {
            b.saw_high = true;
            assert!(!b.report.phase.gate());
            tick(&mut b, SAMPLE, None, 0.).unwrap();
        }
        wait(&mut b);
        assert!(b.report.formula_checked);
        tick(&mut b, SAMPLE, Some(cmd), 0.).unwrap();
        calibrate(&mut b);
        let mut controller = None;
        let mut references = Vec::new();
        let mut q = 0.;
        for _ in 0..60 {
            if let Some(update) = b.step(b.report.tick + 1, SAMPLE, None, q).unwrap()
                && let Some(w) = update.window
            {
                if let Some(cfg) = b.take_motion_config().copied() {
                    controller = Some(Motion::new(Motor::BENCH, cfg).unwrap());
                }
                let c = controller.as_mut().unwrap();
                let target = b.report.reference.unwrap();
                references.push(target);
                c.reference(target).unwrap();
                q = c.step(w).unwrap();
                if references.len() == 1 {
                    assert!(q > 0. && q <= SLEW);
                    if mode == 0 {
                        assert_eq!(q, SLEW);
                    }
                    if mode == 1 {
                        assert!((c.ramp() - 0.005968 * std::f32::consts::TAU / 60.).abs() < 1e-8);
                    }
                }
            }
        }
        assert_eq!(references, [100, -100, 0]);
        tick(&mut b, SAMPLE, None, q).unwrap();
        assert_eq!(b.report.phase, Phase::Stopping);
    }
    upload.append(b"5 0000");
    assert!(upload.command(test).is_none());
    upload.append(b"0 64009cff0000");
    upload.append(b"3 ZZ00");
    assert!(upload.command(test).is_none());
}

#[test]
fn a_plan_without_a_time_limit_repeats_until_stop() {
    use xdrive_control::trajectory::Upload;
    let mut upload = Upload::default();
    upload.append(b"0 64009cff0000");
    let run = |mode: u32, model: &str| {
        upload.command(
            format!(
                "{mode} 3 1 1806272030 RUN RUST1 50001 {mode} 0 200 60000 480 0 550 1150 480 160 180 10000 5968 500 10 100 {model}"
            )
            .as_bytes(),
        )
    };
    for (mode, model) in [(0, BYPASS), (1, TRACK), (2, TRACK)] {
        let mut b = Bench::default();
        wait(&mut b);
        let check = format!("{mode} 3 1 1806272030 TEST RUST1 20000");
        tick(&mut b, SAMPLE, upload.command(check.as_bytes()), 0.).unwrap();
        for _ in 0..10000 {
            b.saw_high = true;
            tick(&mut b, SAMPLE, None, 0.).unwrap();
        }
        wait(&mut b);
        let start = run(mode, model);
        assert!(start.is_some());
        tick(&mut b, SAMPLE, start, 0.).unwrap();
        calibrate(&mut b);
        let mut references = Vec::new();
        while references.len() < 8 {
            if let Some(update) = b.step(b.report.tick + 1, SAMPLE, None, 0.).unwrap()
                && update.window.is_some()
            {
                references.push(b.report.reference.unwrap());
            }
        }
        assert_eq!(references, [100, -100, 0, 100, -100, 0, 100, -100]);
        tick(&mut b, SAMPLE, Some(Command::Stop), 0.).unwrap();
        assert_eq!(b.report.phase, Phase::Stopping);
    }
}

#[test]
fn aperture_rejects_every_wrong_level_before_shutdown() {
    use xdrive_control::telemetry::{aperture_word, pin_levels};
    for (phase, expected) in [
        (Phase::Idle, 0),
        (Phase::Test, 0xe000),
        (Phase::Pause, 0),
        (Phase::Restart, 0xe000),
        (Phase::Offsets, 0x1000),
        (Phase::Drive, 0xf000),
        (Phase::Stopping, 0xf000),
    ] {
        for a in 0..8 {
            for b in 0..16 {
                let pins = pin_levels(phase, (a << 8) | 0xf8ff, (b << 12) | 0xfff);
                if a == 0 && b << 12 == expected {
                    assert_eq!(pins.check(), Ok(()));
                } else {
                    assert_eq!(pins.check(), Err(Fault::Aperture));
                }
            }
        }
    }
    // At the failing sample PA9 is high and PB13 low. USB reports the
    // latched pre-shutdown sample together with the subsequent off marker.
    let pins = pin_levels(Phase::Drive, 0x200, 0xd000);
    let mut frame = Snapshot {
        sample: Report {
            phase: Phase::Halt,
            tick: 30400,
            run: 30000,
            bus: 1564,
            ..Report::default()
        },
        off: true,
        fault: Fault::Aperture as u32 + 1,
        aperture: aperture_word(Phase::Drive, 3176, true, pins),
        ..Snapshot::default()
    };
    let mut line = String::new();
    frame.write(&mut line).unwrap();
    assert_eq!(line, include_str!("aperture.txt"));
    frame.fault = Fault::Gate as u32 + 1;
    line.clear();
    frame.write(&mut line).unwrap();
    assert!(!line.contains("PINS"));
}

#[test]
fn a_run_starts_with_a_neutral_carrier_pair() {
    let mut b = drive(RUN);
    assert!(b.needs_angle());
    let first = b
        .step(b.report.tick + 1, SAMPLE, None, 0.)
        .unwrap()
        .unwrap();
    assert!(first.duty.is_none() && first.window.is_none());
    assert!(!b.needs_angle());
    let second = b
        .step(b.report.tick + 1, SAMPLE, None, 0.)
        .unwrap()
        .unwrap();
    assert_eq!(second.duty, Some([2100; 3]));
    assert!(second.window.is_none());
    assert!(b.needs_angle());
}

#[test]
fn restart_never_grants_a_check_on_stop_or_a_queued_run() {
    for pause in [0, 2447, 2448] {
        for command in [Command::Stop, parse(RUN.as_bytes())] {
            let mut b = Bench::default();
            wait(&mut b);
            tick(&mut b, SAMPLE, Some(parse(b"TEST RUST1 20000")), 0.).unwrap();
            b.saw_high = true;
            for i in 1..=10000 {
                assert_eq!(b.restart_stage(), (i == 10000).then_some(0));
                tick(&mut b, SAMPLE, None, 0.).unwrap();
            }
            for _ in 0..pause {
                tick(&mut b, SAMPLE, None, 0.).unwrap();
            }
            assert!(!b.report.checked && !b.report.phase.gate());
            let stopping = matches!(command, Command::Stop);
            let result = tick(&mut b, SAMPLE, Some(command), 0.);
            if stopping {
                assert_eq!(result, Ok(()));
                assert_eq!(b.report.phase, Phase::Idle);
            } else {
                assert_eq!(result, Err(Fault::Command));
            }
            assert!(!b.report.checked && !b.report.phase.gate());
        }
    }
}

#[test]
fn restart_report_preserves_first_pin_failure_and_preload_readback() {
    use xdrive_control::telemetry::{aperture_word, pin_levels};
    let capture = |phase, b| aperture_word(phase, 3829, true, pin_levels(phase, 0, b));
    let mut frame = Snapshot {
        sample: Report {
            tick: 30400,
            run: 30000,
            phase: Phase::Halt,
            bus: 1564,
            restart_count: 1926,
            restart: [
                [capture(Phase::Test, 0xe000), 0x555, 0x8054, 2879, 2840, 513],
                [capture(Phase::Pause, 0), 0, 0, 0, 0, 0],
                [0, 0x555, 0x8054, 2100, 2100, 2100],
            ],
            ..Report::default()
        },
        off: true,
        fault: Fault::Aperture as u32 + 1,
        aperture: capture(Phase::Restart, 0x6000),
        ..Snapshot::default()
    };
    let mut line = String::new();
    frame.write(&mut line).unwrap();
    assert_eq!(line, include_str!("restart.txt"));
    for (phase, index) in [(Phase::Pause, 1), (Phase::Restart, 2)] {
        frame.sample.phase = phase;
        assert_eq!(frame.sample.check_restart_compare(), Ok(()));
        for channel in 3..6 {
            let mut wrong = frame.sample;
            wrong.restart[index][channel] ^= 1;
            assert_eq!(wrong.check_restart_compare(), Err(Fault::Pwm));
        }
    }
    frame.sample.phase = Phase::Idle;
    frame.sample.checked = true;
    frame.sample.restart[2][0] = capture(Phase::Restart, 0xe000);
    frame.fault = 0;
    line.clear();
    frame.write(&mut line).unwrap();
    assert!(line.contains(" REF 0 0 RESTART 1926 "));
    assert!(!line.contains(" PINS "));
    assert!(line.len() < 512);
}
