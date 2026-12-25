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
const RUN: &str =
    "RUN RUST1 50001 1 250 200 60000 480 0 550 1150 480 160 180 10000 5968 500 10 14900 100";

fn tick(b: &mut Bench, sample: Sample, cmd: Option<Command>, request: f32) -> Result<(), Fault> {
    b.step(b.report.tick.wrapping_add(1), sample, cmd, request)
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
            if let Some((w, config)) = update.window {
                if let Some(c) = config {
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
    let command = if cmd.starts_with("LAB ") {
        xdrive_control::command::lab(cmd.as_bytes()).unwrap().0
    } else {
        parse(cmd.as_bytes())
    };
    tick(&mut b, SAMPLE, Some(command), 0.).unwrap();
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
        let cmd = parse(RUN.replace("50001", &b.report.tick.to_string()).as_bytes());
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
                let (w, cfg) = u.window.unwrap();
                let mut motion = Motion::new(Motor::BENCH, cfg.unwrap()).unwrap();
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
    assert_eq!(coast(&mut b, -8), Err(Fault::Speed));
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
fn upright_accounts_for_coast_before_and_during_calibration() {
    let mut b = checked();
    // The server took its reference at -90°. Advance another 100 counts
    // before the command, then cross the rotor wrap during calibration.
    b.report.position = -32768 + 100;
    let cmd = parse(format!("{}-90000", INDEXED.trim_end_matches('0')).as_bytes());
    tick(&mut b, SAMPLE, Some(cmd), 0.).unwrap();
    coast(&mut b, 3).unwrap();
    assert_eq!(b.report.position, 100 + 3 * 2448);
    let mut b = start(&INDEXED.replace("110000", "1000"));
    assert_eq!(coast(&mut b, -1), Err(Fault::Travel));
    assert!(!b.report.phase.pwm());
}

#[test]
fn check_setup_is_separate_from_the_first_current_sample() {
    let mut b = Bench::default();
    wait(&mut b);
    // Replay the 138-tick age at the observed LATE fault.
    let test = parse(b"TEST RUST1 86596");
    assert!(b.step(86734, SAMPLE, Some(test), 0.).unwrap().is_none());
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
    let (w, cfg) = update.window.unwrap();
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
        RUN.replace("10 14900", "0 14900"),
        RUN.replace("200 60000", "7001 60000"),
        RUN.replace("200 60000", "200 0"),
        RUN.replace("14900 100", "14900 201"),
        RUN.replace("1 250", "0 250"),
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
        RUN.replace("10 14900", "11 14900"),
        RUN.replace("200 60000", "49 60000")
            .replace("14900 100", "14900 40"),
        RUN.replace("200 60000", "7000 90000")
            .replace("10000 5968", "720000 90000"),
        RUN.replace("1 250", "2 -1000"),
        RUN.replace("1 250", "0 -100").replace("14900", "0"),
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
    frame.write(&mut line, None).unwrap();
    assert_eq!(
        line,
        format!("{} REF 0 0\n", include_str!("rust1.txt").trim_end())
    );
}

#[test]
fn read_keeps_fault_tick_and_only_joins_matching_drive_data() {
    use xdrive_control::experiment::Reading;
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
    let render = |s: &Snapshot, run| {
        let mut line = String::new();
        let reading = Reading {
            tick: 13,
            event: 2,
            ..Reading::default()
        };
        s.write(&mut line, Some((run, reading))).unwrap();
        line
    };
    let run = snapshot.sample.run;
    let first = render(&snapshot, run);
    assert_eq!(first.split_whitespace().count(), 26);
    assert!(first.starts_with("RUST1 1660164 1 "));
    snapshot.sample.phase = Phase::Halt;
    snapshot.worst = 8001;
    snapshot.off = true;
    snapshot.fault = Fault::Late as u32 + 1;
    let fault = render(&snapshot, run);
    assert!(fault.starts_with("RUST1 1660164 5 "));
    assert!(fault.contains(" 8001 1659763 "));
    assert!(fault.ends_with(" 1 17\n"));
    let drive = Snapshot {
        sample: Report {
            run,
            phase: Phase::Drive,
            ..Report::default()
        },
        ..Snapshot::default()
    };
    assert_eq!(render(&drive, run - 1).split_whitespace().count(), 26);
    let live = render(&drive, run);
    assert!(live.contains(" LAB 13 2 "));
    assert_eq!(live.split_whitespace().count(), 43);
}

#[test]
fn wraps_ticks_without_extending_the_lease() {
    let mut b = checked();
    let stamp = u32::MAX - 100;
    let run = parse(RUN.replace("50001", &stamp.to_string()).as_bytes());
    b.step(stamp + 1, SAMPLE, Some(run), 0.).unwrap();
    b.step(3, SAMPLE, Some(Command::Keep(2, stamp)), 0.)
        .unwrap();
    assert!(matches!(
        b.step(7, SAMPLE, Some(Command::Keep(2, stamp)), 0.),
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
        .replace("14900", "0")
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
    "RUN RUST1 50001 3 0 200 3000 480 0 550 1150 480 160 180 10000 5968 500 10 0 100";
const PROBE: &str =
    "RUN RUST1 50001 4 0 200 3000 1000 0 550 1150 1000 160 180 349 5968 500 10 0 100";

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
                .step(b.report.tick + 1, SAMPLE, command.take(), q)
                .unwrap()
                .unwrap();
            if let Some((w, cfg)) = u.window {
                if let Some(c) = cfg {
                    assert!(controller.is_none());
                    controller = Some(Motion::new(Motor::BENCH, c).unwrap());
                }
                let m = controller.as_mut().unwrap();
                m.set_target(u.target.unwrap()).unwrap();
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
    let (_, Some(cfg)) = b
        .step(b.report.tick + 1, SAMPLE, None, 0.)
        .unwrap()
        .unwrap()
        .window
        .unwrap()
    else {
        panic!()
    };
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

#[test]
fn current_probe_is_finite_balanced_and_interruptible() {
    for s in [
        // The peak must cover the 180 mA level. The test has a fixed length.
        PROBE.replace("200 3000", "179 3000"),
        PROBE.replace("1000 0 550", "1000 5 550"),
        PROBE.replace("4 0 200", "4 1 200"),
    ] {
        assert!(matches!(parse(s.as_bytes()), Command::Invalid));
    }
    for s in [
        PROBE.replace("200 3000", "1000 30000"),
        PROBE.replace("550 1150", "2000 5000"),
    ] {
        assert!(matches!(parse(s.as_bytes()), Command::Run(..)));
    }
    let mut b = drive(PROBE);
    let mut sum = 0.;
    for index in 0..4096 {
        let cmd = (index % 800 == 0).then_some(Command::Keep(b.report.tick, 50001));
        let update = b.step(b.report.tick + 1, SAMPLE, cmd, 0.).unwrap().unwrap();
        assert!(update.window.is_none());
        let (n, packed) = update.trace.unwrap();
        assert_eq!(n, index);
        assert_eq!(packed & 4095, 0);
        assert_eq!(
            b.report.request,
            [0.08, 0.18, -0.08, -0.18][(index as usize / 128) % 4]
        );
        sum += b.report.request;
    }
    assert!(sum.abs() < 1e-4);
    assert!(
        b.step(b.report.tick + 1, SAMPLE, None, 0.)
            .unwrap()
            .unwrap()
            .trace
            .is_none()
    );
    assert_eq!(b.report.phase, Phase::Stopping);
    let mut b = drive(PROBE);
    tick(&mut b, SAMPLE, None, 0.).unwrap();
    tick(&mut b, SAMPLE, Some(Command::Stop), 0.).unwrap();
    assert_eq!(b.report.phase, Phase::Stopping);
    assert!(b.report.request < 0.08);
    let mut b = drive(PROBE);
    for rotor in (10..=120).step_by(10) {
        tick(&mut b, Sample { rotor, ..SAMPLE }, None, 0.).unwrap();
    }
    assert_eq!(
        tick(
            &mut b,
            Sample {
                rotor: 130,
                ..SAMPLE
            },
            None,
            0.
        ),
        Err(Fault::Travel)
    );
}

const INDEXED: &str =
    "RUN RUST1 50001 5 0 200 15000 480 0 550 1150 480 160 180 110000 5968 500 10 14500 100 0";

fn indexed_controller() -> (Bench, Motion) {
    indexed_with(INDEXED)
}

fn indexed_with(run: &str) -> (Bench, Motion) {
    let mut b = drive(run);
    loop {
        let u = b
            .step(b.report.tick + 1, SAMPLE, None, 0.)
            .unwrap()
            .unwrap();
        if let Some((_, Some(cfg))) = u.window {
            return (b, Motion::new(Motor::BENCH, cfg).unwrap());
        }
    }
}

#[test]
fn indexed_ladrc_repeats_in_both_directions_with_gravity() {
    use std::f32::consts::TAU;
    use xdrive_control::motion::{Feedback, Target};
    for (run, period_ms, peak) in [
        (INDEXED, 3000, 0.2),
        (
            "RUN RUST1 50001 5 0 3000 50000 3000 0 500 1000 1000 160 180 110000 5968 500 10 14500 100 0",
            1000,
            3.,
        ),
    ] {
        for sign in [1., -1.] {
            let (_, mut m) = indexed_with(run);
            let mut position = 0_f32;
            let mut speed = 0_f32;
            let mut counts = 0;
            let mut current = 0_f32;
            for step in 1..=12 {
                let goal = sign * step as f32 * TAU / 4.;
                let phase = (goal + TAU / 2.).rem_euclid(TAU) - TAU / 2.;
                let target = Target {
                    angle: phase,
                    ..Default::default()
                };
                m.set_target(target).unwrap();
                for k in 0..period_ms {
                    if k % 40 == 0 {
                        m.set_target(target).unwrap();
                    }
                    speed += (145. * current + 4. * position.sin() - 0.5 * speed) * 0.001;
                    position += speed * 0.001;
                    let next = (position * 131072. / TAU).round() as i32;
                    current = m
                        .step(Feedback {
                            counts: next - counts,
                            mean_q: current,
                            ..Default::default()
                        })
                        .unwrap();
                    counts = next;
                    assert!(current.abs() <= peak);
                }
                assert!(
                    (position - goal).abs() < 0.015,
                    "step {step} got {position} for {goal}"
                );
                assert!(speed.abs() < 0.04);
            }
        }
    }
}
#[test]
fn repeated_index_does_not_reset_the_travel_guard() {
    let (mut b, _) = indexed_controller();
    let mut sample = SAMPLE;
    for k in 0..8200 {
        let cmd = (k % 800 == 0)
            .then(|| parse(format!("INDEX {} 50001 90000", b.report.tick).as_bytes()));
        // Emulate a shaft moving past 90 degrees at about 46 rpm.
        sample.rotor = sample.rotor.wrapping_sub(5) & 16383;
        if let Err(f) = tick(&mut b, sample, cmd, 0.) {
            assert_eq!(f, Fault::Travel);
            assert!(k * 5 * 360 < 110 * 131072);
            assert!((k + 1) * 5 * 360 >= 110 * 131072);
            return;
        }
    }
    panic!("travel must trip");
}

#[test]
fn index_requires_fresh_lease_and_adjacent_tracked_target() {
    for cmd in [
        "INDEX 52470 50002 90000",
        "INDEX 50001 50001 90000",
        "INDEX 52470 50001 180000",
        "INDEX 52470 50001 45000",
        "SET 52470 50001 0 0 0 0 0",
    ] {
        let (mut b, _) = indexed_controller();
        assert_eq!(
            tick(&mut b, SAMPLE, Some(parse(cmd.as_bytes())), 0.),
            Err(Fault::Command)
        );
    }
    let (mut b, _) = indexed_controller();
    tick(&mut b, SAMPLE, Some(parse(b"INDEX 52469 50001 90000")), 0.).unwrap();
    for _ in 0..20 {
        tick(&mut b, SAMPLE, None, 0.).unwrap();
    }
    // The host decides when the previous snap is close enough. A shaft that
    // never followed still meets the travel guard.
    assert_eq!(
        tick(
            &mut b,
            SAMPLE,
            Some(parse(b"INDEX 52490 50001 -180000")),
            0.
        ),
        Err(Fault::Travel)
    );
    let (mut b, _) = indexed_controller();
    tick(&mut b, SAMPLE, Some(parse(b"INDEX 52469 50001 0")), 0.).unwrap();
    tick(&mut b, SAMPLE, Some(Command::Stop), 0.).unwrap();
    assert_eq!(b.report.phase, Phase::Stopping);
}

#[test]
fn cadence_allows_motion_within_speed_and_position_guards() {
    use std::f32::consts::TAU;
    for (rpm, error_deg, accepted) in [
        (1.05, 0.9, true),
        (-5.52, -1.5, true),
        (0., 3.1, true),
        (15.1, 0., false),
    ] {
        let (mut b, _) = indexed_controller();
        b.report.position = (error_deg * 131072. / 360.) as i32;
        b.report.speed = rpm * TAU / 60.;
        let cmd = parse(format!("INDEX {} 50001 90000", b.report.tick).as_bytes());
        let result = tick(&mut b, SAMPLE, Some(cmd), 0.);
        assert_eq!(
            result,
            if accepted {
                Ok(())
            } else {
                Err(Fault::Command)
            }
        );
    }
}

#[test]
fn index_crosses_wrap_with_one_continuous_run_and_times_out() {
    let (mut b, _) = indexed_controller();
    let mut sample = SAMPLE;
    for goal in [90000, -180000, -90000, 0, 90000] {
        for k in 0..9000 {
            let cmd = (k % 800 == 0)
                .then(|| parse(format!("INDEX {} 50001 {goal}", b.report.tick).as_bytes()));
            if k < 8192 {
                sample.rotor = sample.rotor.wrapping_sub(4) & 16383;
            }
            tick(&mut b, sample, cmd, 0.).unwrap();
        }
        assert_eq!(b.report.phase, Phase::Drive);
        assert_eq!(b.report.run, 50001);
        assert_eq!(b.report.position, goal / 90000 * 32768);
    }
    for _ in 0..4000 {
        if let Err(f) = tick(&mut b, sample, None, 0.) {
            assert_eq!(f, Fault::Timeout);
            return;
        }
    }
    panic!("index command must not outlive the lease");
}

#[test]
fn motion_trace_preserves_signed_counts_and_current_sum() {
    for (counts, sum) in [(-141, 140000), (141, -140000), (-1, -1), (0, 0)] {
        let word = xdrive_control::motion::Feedback {
            counts,
            mean_q: sum as f32 / 20000.,
            ..Default::default()
        }
        .trace_word() as i32;
        assert_eq!((word << 23) >> 23, counts);
        assert_eq!(word >> 9, sum);
    }
}

#[test]
fn only_a_checked_lab_drive_accepts_fresh_push_frames() {
    let packet=b"LAB RUST1 50001 1 0 200 3000 480 30000 550 1150 480 160 180 10000 5968 500 10 14900 100 0 20 1000 600 100 100 10000 9 100 100 100 2000 1 8 100 73 100 100 100";
    let (cmd, _) = xdrive_control::command::lab(packet).unwrap();
    let mut b = Bench::default();
    b.report.tick = 30000;
    wait(&mut b);
    assert_eq!(tick(&mut b, SAMPLE, Some(cmd), 0.), Err(Fault::Unchecked));
    let cmd = parse(b"PUSH 52440 50001 1 1 20");
    let mut ordinary = drive(RUN);
    assert_eq!(
        tick(&mut ordinary, SAMPLE, Some(cmd), 0.),
        Err(Fault::Command)
    );
    let mut active = drive(core::str::from_utf8(packet).unwrap());
    tick(&mut active, SAMPLE, Some(cmd), 0.).unwrap();
    for _ in 1..19 {
        tick(&mut active, SAMPLE, None, 0.).unwrap();
    }
    let frame = active
        .step(active.report.tick + 1, SAMPLE, None, 0.)
        .unwrap()
        .unwrap();
    assert!(frame.lab && frame.push.is_some() && frame.window.is_some());
    assert_eq!(
        tick(&mut active, SAMPLE, Some(cmd), 0.),
        Err(Fault::Command)
    );
}

#[path = "../board/slot.rs"]
mod slot;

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
    // Same mode, gains, current, speed and voltage limits as both LATE logs.
    let mut b = drive(
        "RUN RUST1 50001 2 500 3000 50000 5000 0 500 1000 1000 160 180 10000 5968 500 10 14900 3000",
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
        let update = b.step(b.report.tick + 1, input, keep, q).unwrap().unwrap();
        assert_eq!(update.duty.is_some(), k % 2 == 0);
        assert_eq!(update.window.is_some(), k % 20 == 0);
        if let Some((feedback, cfg)) = update.window {
            if let Some(cfg) = cfg {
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

const OSCILLATE: &str = "RUN RUST1 50001 6 60000 200 30000 1000 0 550 1150 480 160 180 70000 60000 500 10 14500 100 2000 3000 0";

#[test]
fn moving_calibration_preserves_taught_endpoints_and_travel() {
    use xdrive_control::motion::Goal;
    let mut b = start(OSCILLATE);
    coast(&mut b, 1).unwrap();
    assert_eq!(b.report.position, 0);
    let sample = Sample {
        rotor: b.report.rotor,
        ..SAMPLE
    };
    for _ in 0..19 {
        tick(&mut b, sample, None, 0.).unwrap();
    }
    let u = b
        .step(b.report.tick + 1, sample, None, 0.)
        .unwrap()
        .unwrap();
    let Goal::Oscillate(cycle) = u.window.unwrap().1.unwrap().goal else {
        panic!()
    };
    let coast_angle = 2448. * std::f32::consts::TAU / 131072.;
    assert!((cycle.reference(0)[0] + coast_angle).abs() < 1e-6);
    assert!((cycle.reference(1000)[0] + coast_angle - 60_f32.to_radians()).abs() < 1e-6);

    // Opposite coast puts the far endpoint past the 70 degree travel stop.
    let mut b = start(OSCILLATE);
    assert_eq!(coast(&mut b, -2), Err(Fault::Travel));
    assert!(!b.report.phase.pwm());
}

#[test]
fn teach_wrap_loss_and_start_interlock() {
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
    let mut b = checked();
    let cmd = parse(format!("{}37", OSCILLATE.trim_end_matches('0')).as_bytes());
    assert_eq!(tick(&mut b, SAMPLE, Some(cmd), 0.), Err(Fault::Travel));
    for cmd in [
        OSCILLATE.replace("2000 3000", "2000 499"),
        OSCILLATE.replace("2000 3000", "1000 3000"),
        OSCILLATE.replace("30000", "15000"),
        OSCILLATE.replace("70000", "60000"),
        OSCILLATE.replace("2000 3000 0", "2000 3000"),
    ] {
        assert!(matches!(parse(cmd.as_bytes()), Command::Invalid), "{cmd}");
    }
}

#[test]
fn repeated_round_trips_follow_both_profiles_without_a_tracking_trip() {
    use std::f32::consts::TAU;
    use xdrive_control::motion::Feedback;
    for constant in [true, false] {
        let run = if constant {
            OSCILLATE
                .replace("2000 3000", "-2000 3000")
                .replace("6 60000", "6 -60000")
        } else {
            OSCILLATE.to_owned()
        };
        let (_, mut m) = indexed_with(&run);
        let mut position = 0_f32;
        let mut speed = 0_f32;
        let mut counts = 0;
        let mut current = 0_f32;
        for ms in 0..10000 {
            speed += (145. * current - 0.5 * speed) * 0.001;
            position += speed * 0.001;
            let next = (position * 131072. / TAU).round() as i32;
            current = m
                .step(Feedback {
                    counts: next - counts,
                    mean_q: current,
                    ..Default::default()
                })
                .unwrap();
            counts = next;
            let tick = ms % 5000;
            let phase = if tick < 2000 {
                tick as f32 / 2000.
            } else {
                (tick - 2000) as f32 / 3000.
            };
            let leg = 2. * phase.min(1. - phase);
            let expected = if !constant {
                0.5 * (1. - (TAU * phase).cos())
            } else if leg < 0.5 {
                -2. * leg * leg
            } else {
                2. * (1. - leg).powi(2) - 1.
            };
            assert!(
                (position - expected * TAU / 6.).abs() < 0.01,
                "{ms} {position}"
            );
        }
        let (_, mut stalled) = indexed_with(&run);
        // Hold measured position at zero through both full 60° excursions.
        for _ in 0..5000 {
            stalled.step(Feedback::default()).unwrap();
        }
    }
}

fn balance_run(zero: i32) -> String {
    format!(
        "RUN RUST1 100001 7 0 1000 60000 3000 3000 550 1150 3000 160 180 30000 5968 500 10 0 500 {zero} {}",
        xdrive_control::balance_coefficients::DESIGN
    )
}

fn rehearsed() -> Bench {
    pendulum_check(7)
}
fn pendulum_check(mode: u8) -> Bench {
    checked_sweep(mode, " 4000 450 2800 160 1600 190 250 1000 30000")
}
fn checked_sweep(mode: u8, sweep: &str) -> Bench {
    let mut b = Bench::default();
    wait(&mut b);
    tick(
        &mut b,
        SAMPLE,
        Some(parse(
            format!(
                "TEST RUST1 20000 {mode}{}",
                if mode == 8 { sweep } else { "" }
            )
            .as_bytes(),
        )),
        0.,
    )
    .unwrap();
    let mut control = None;
    let mut q = 0.;
    let mut windows = 0;
    let ticks = if mode == 7 { 60000 } else { 10000 };
    for k in 1..=ticks {
        assert!(!b.report.phase.gate());
        b.saw_high = true;
        if let Some(update) = b.step(20001 + k, SAMPLE, None, q).unwrap()
            && let Some((w, cfg)) = update.window
        {
            if let Some(c) = cfg {
                control = Some(Motion::new(Motor::BENCH, c).unwrap());
            }
            let c = control.as_mut().unwrap();
            q = c.step(w).unwrap();
            assert!(q.abs() <= 0.2 && c.upper().unwrap().is_finite());
            windows += 1;
        }
    }
    assert_eq!(windows, ticks / 20 - 1);
    finish_restart(&mut b, SAMPLE);
    for _ in 2449..HZ {
        tick(&mut b, SAMPLE, None, 0.).unwrap();
    }
    assert!(b.report.balance && b.report.checked);
    b
}

#[test]
fn balance_requires_specific_rehearsal_zero_and_bounded_packet() {
    let run = balance_run(0);
    let mut moving = rehearsed();
    moving.report.speed = 1.;
    assert_eq!(
        tick(&mut moving, SAMPLE, Some(parse(run.as_bytes())), 0.),
        Err(Fault::Unchecked)
    );
    for invalid in [
        run.replace("3000 3000 550", "3000 0 550"),
        format!("{run}0"),
        run.replace("1000 60000", "7001 60000"),
    ] {
        assert!(matches!(parse(invalid.as_bytes()), Command::Invalid));
    }
    // No Double pendulum ceilings beyond the hardware ones.
    for valid in [
        run.replace("1000 60000", "3000 60000"),
        run.replace("30000 ", "90000 "),
    ] {
        assert!(
            matches!(parse(valid.as_bytes()), Command::Run(..)),
            "{valid}"
        );
    }
    for (mut b, cmd) in [
        (checked(), run.replace("100001", "50001")),
        (rehearsed(), RUN.replace("50001", "100001")),
        (rehearsed(), balance_run(37)),
    ] {
        assert_eq!(
            tick(&mut b, SAMPLE, Some(parse(cmd.as_bytes())), 0.),
            Err(Fault::Unchecked)
        );
    }
}

#[test]
fn balance_one_shot_release_watchdog_and_measured_travel() {
    let mut b = rehearsed();
    tick(&mut b, SAMPLE, Some(parse(balance_run(-12).as_bytes())), 0.).unwrap();
    calibrate(&mut b);
    assert_eq!(b.report.position, 12);
    let mut timed = rehearsed();
    tick(
        &mut timed,
        SAMPLE,
        Some(parse(balance_run(0).as_bytes())),
        0.,
    )
    .unwrap();
    calibrate(&mut timed);
    assert_eq!(
        timed.step(104001, SAMPLE, None, 0.).err(),
        Some(Fault::Timeout)
    );
    tick(&mut b, SAMPLE, Some(Command::Stop), 0.).unwrap();
    for _ in 0..40 {
        tick(&mut b, SAMPLE, None, 0.).unwrap();
    }
    assert_eq!(b.report.phase, Phase::Idle);
    assert!(!b.report.checked);
    let mut b = rehearsed();
    tick(&mut b, SAMPLE, Some(parse(balance_run(0).as_bytes())), 0.).unwrap();
    calibrate(&mut b);
    b.report.position = 10923;
    assert_eq!(tick(&mut b, SAMPLE, None, 0.), Err(Fault::Capture));
}

#[test]
fn hanging_sweep_has_a_separate_gate_check_and_fixed_limits() {
    let packet = format!(
        "RUN RUST1 50001 8 0 200 10000 1000 4000 550 1150 1000 160 180 9000 5968 500 10 0 100 0 {} 450 2800 160 1600 190 250 1000 30000",
        xdrive_control::balance_coefficients::DESIGN
    );
    // Only what the sweep and its recording need.
    for invalid in [
        packet.replace("1000 4000 550", "1000 0 550"),
        packet.replace("1000 4000 550", "1000 5000 550"),
        packet.replace("250 1000 30000", "250 300 30000"),
        packet.replace("250 1000 30000", "250 50 30000"),
        packet.replace("190 250 1000", "190 0 1000"),
        packet.replace("1000 30000", "1000 0"),
        packet.replace("2800 160 1600", "2800 -1 1600"),
        packet.replace("450 2800", "0 2800"),
    ] {
        assert!(
            matches!(parse(invalid.as_bytes()), Command::Invalid),
            "{invalid}"
        );
    }
    // No per-mode current, speed, travel or shape ceilings.
    for valid in [
        packet.replace("0 200 10000", "0 2000 30000"),
        packet.replace(" 9000 5968", " 90000 5968"),
        packet.replace("2800 160 1600", "2800 1800 1600"),
        packet.replace("450 2800", "2800 450"),
        packet.replace("190 250 1000", "190 3000 1000"),
    ] {
        assert!(
            matches!(parse(valid.as_bytes()), Command::Run(..)),
            "{valid}"
        );
    }
    let mut wrong = rehearsed();
    assert_eq!(
        tick(
            &mut wrong,
            SAMPLE,
            Some(parse(packet.replace("50001", "100001").as_bytes())),
            0.
        ),
        Err(Fault::Unchecked)
    );
    let mut b = pendulum_check(8);
    assert!(b.report.learning);
    tick(&mut b, SAMPLE, Some(parse(packet.as_bytes())), 0.).unwrap();
    calibrate(&mut b);
    let mut q = 0.;
    let mut controller = None;
    let mut peak = 0_f32;
    let mut windows = 0;
    for _ in 0..80000 {
        let tick = b.report.tick + 1;
        let cmd = tick
            .is_multiple_of(800)
            .then_some(Command::Keep(tick, b.report.run));
        if let Some(update) = b.step(tick, SAMPLE, cmd, q).unwrap()
            && let Some((w, cfg)) = update.window
        {
            if let Some(c) = cfg {
                controller = Some(Motion::new(Motor::BENCH, c).unwrap());
            }
            let next = controller.as_mut().unwrap().step(w).unwrap();
            assert!((next - q).abs() <= SLEW + 1e-6);
            peak = peak.max(next.abs());
            q = next;
            windows += 1;
        }
    }
    assert_eq!(windows, 4000);
    assert!((0.12..=0.2).contains(&peak));
    for _ in 0..50 {
        tick(&mut b, SAMPLE, None, q).unwrap();
    }
    assert_eq!(b.report.phase, Phase::Idle);
    assert!(!b.report.checked);
}

#[test]
fn hanging_long_sweep_records_only_complete_intervals() {
    let sweep = " 30000 350 2000 120 1400 180 500 100 30000";
    let packet = format!(
        "RUN RUST1 50001 8 0 180 9000 800 30000 550 1150 800 160 180 8000 5968 500 10 0 90 0 {} 350 2000 120 1400 180 500 100 30000",
        xdrive_control::balance_coefficients::DESIGN
    );
    let mut wrong = pendulum_check(8);
    assert_eq!(
        tick(&mut wrong, SAMPLE, Some(parse(packet.as_bytes())), 0.),
        Err(Fault::Unchecked)
    );
    let mut b = checked_sweep(8, sweep);
    tick(&mut b, SAMPLE, Some(parse(packet.as_bytes())), 0.).unwrap();
    calibrate(&mut b);
    let mut recorded = 0;
    let mut windows = 0;
    for _ in 0..600000 {
        let tick = b.report.tick + 1;
        let cmd = tick
            .is_multiple_of(800)
            .then_some(Command::Keep(tick, b.report.run));
        if let Some(update) = b.step(tick, SAMPLE, cmd, 0.).unwrap() {
            windows += usize::from(update.window.is_some());
            recorded += usize::from(update.mechanical.is_some());
        }
    }
    assert_eq!((windows, recorded), (30000, 3000));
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
    .write(&mut line, None)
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
    for mode in [0, 1, 2, 8] {
        let learn = "450 2800 160 0 0 250 1000 30000";
        let (gain, check, extra) = match mode {
            8 => (
                0,
                format!(" 8 3 {learn}"),
                format!(
                    " 0 {} {learn}",
                    xdrive_control::balance_coefficients::DESIGN
                ),
            ),
            0 => (0, String::new(), String::new()),
            _ => (14900, String::new(), String::new()),
        };
        let header = format!("{mode} 3 1 1806272030");
        let run = format!(
            "{header} RUN RUST1 50001 {mode} 0 200 60000 480 3 550 1150 480 160 180 10000 5968 500 10 {gain} 100{extra}"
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
            .command(format!("{header} TEST RUST1 20000{check}").as_bytes())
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
                && let Some((w, cfg)) = update.window
            {
                if let Some(cfg) = cfg {
                    controller = Some(Motion::new(Motor::BENCH, cfg).unwrap());
                }
                let c = controller.as_mut().unwrap();
                let target = b.report.reference.unwrap();
                references.push(target);
                c.reference(target).unwrap();
                q = c.step(w).unwrap();
                if references.len() == 1 {
                    assert!(q > 0. && q <= SLEW);
                    if mode == 0 || mode == 8 {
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
    let learn = "450 2800 160 0 0 250 1000 30000";
    let design = xdrive_control::balance_coefficients::DESIGN;
    let run = |mode: u32, gain: u32, extra: &str| {
        upload.command(
            format!(
                "{mode} 3 1 1806272030 RUN RUST1 50001 {mode} 0 200 60000 480 0 550 1150 480 160 180 10000 5968 500 10 {gain} 100{extra}"
            )
            .as_bytes(),
        )
    };
    assert!(run(8, 0, &format!(" 0 {design} {learn}")).is_none());
    for (mode, gain) in [(0, 0), (1, 14900), (2, 14900)] {
        let mut b = Bench::default();
        wait(&mut b);
        let check = format!("{mode} 3 1 1806272030 TEST RUST1 20000");
        tick(&mut b, SAMPLE, upload.command(check.as_bytes()), 0.).unwrap();
        for _ in 0..10000 {
            b.saw_high = true;
            tick(&mut b, SAMPLE, None, 0.).unwrap();
        }
        wait(&mut b);
        let start = run(mode, gain, "");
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
    frame.write(&mut line, None).unwrap();
    assert_eq!(line, include_str!("aperture.txt"));
    frame.fault = Fault::Gate as u32 + 1;
    line.clear();
    frame.write(&mut line, None).unwrap();
    assert!(!line.contains("PINS"));
}

#[test]
fn velocity_and_balance_start_with_the_same_neutral_carrier_pair() {
    let mut balance = rehearsed();
    tick(
        &mut balance,
        SAMPLE,
        Some(parse(balance_run(0).as_bytes())),
        0.,
    )
    .unwrap();
    for mut bench in [start(RUN), balance] {
        calibrate(&mut bench);
        assert!(bench.needs_angle());
        let first = bench
            .step(bench.report.tick + 1, SAMPLE, None, 0.)
            .unwrap()
            .unwrap();
        assert!(first.duty.is_none() && first.window.is_none());
        assert!(!bench.needs_angle());
        let second = bench
            .step(bench.report.tick + 1, SAMPLE, None, 0.)
            .unwrap()
            .unwrap();
        assert_eq!(second.duty, Some([2100; 3]));
        assert!(second.window.is_none());
        assert!(bench.needs_angle());
    }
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
    frame.write(&mut line, None).unwrap();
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
    frame.write(&mut line, None).unwrap();
    assert!(line.contains(" REF 0 0 RESTART 1926 "));
    assert!(!line.contains(" PINS "));
    assert!(line.len() < 512);
}
