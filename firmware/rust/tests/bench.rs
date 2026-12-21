use xdrive_control::{
    Fault, HZ,
    bench::{Bench, Phase, Report},
    command::{Command, parse},
    current::Sample,
    driver::Calibration,
    model::Motor,
    motion::Motion,
    telemetry::Frame,
};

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
            assert!(update.duty.iter().all(|d| (169..=2879).contains(d)));
            for (low, count) in lowest.iter_mut().zip(update.duty) {
                *low = (*low).min(count);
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
    assert_eq!(b.report.phase, Phase::Idle);
    assert!(b.report.checked);
    wait(&mut b);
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
    let mut index = 0;
    for k in 1..=2448 {
        assert!(!b.report.phase.pwm());
        assert!(b.report.phase.gate());
        if b.driver_command().is_some() {
            assert_eq!(k, 240 + index);
            b.driver_reply(REPLIES[index]).unwrap();
            index += 1;
        }
        tick(&mut b, SAMPLE, None, 0.).unwrap();
    }
    assert_eq!(index, 13);
    assert_eq!(b.report.phase, Phase::Drive);
    b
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
    assert_eq!(first.duty, [2100; 3]);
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
    assert_eq!(first.duty, [2100; 3]);
    assert_eq!(b.report.current.d, 0.);
    assert_eq!(b.report.current.q, 0.);
    assert_eq!(b.report.voltage.d, 0.);
    assert_eq!(b.report.voltage.q, 0.);
}

#[test]
fn check_required_and_never_queued() {
    let mut b = Bench::default();
    tick(&mut b, SAMPLE, Some(parse(RUN.as_bytes())), 0.).unwrap();
    wait(&mut b);
    assert_eq!(b.report.phase, Phase::Idle);
    let run = RUN.replace("50001", "20001");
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
    tick(
        &mut b,
        Sample {
            rotor: 18,
            ..SAMPLE
        },
        None,
        0.,
    )
    .unwrap();
    assert_eq!(b.report.phase, Phase::Idle);
    assert!(!b.report.ready);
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
    assert!(motion.step(w).unwrap().abs() <= 0.004);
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
    assert!(!b.report.ready);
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
        RUN.replace("480 0", "9691 0"),
        RUN.replace("480 160", "9691 160"),
        RUN.replace("550 1150", "9 0"),
        RUN.replace("550 1150", "100001 0"),
        RUN.replace("550 1150", "10 -1"),
        RUN.replace("550 1150", "10 10001"),
        RUN.replace("14900", "0"),
        RUN.replace("10 14900", "11 14900"),
        RUN.replace("200 60000", "49 60000"),
        RUN.replace("1 250", "0 250"),
        RUN.replace("1 250", "2 10000"),
        RUN.replace("RUST1", "SERVO7"),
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
        RUN.replace("1 250", "2 -1000"),
        RUN.replace("1 250", "0 -100").replace("14900", "0"),
    ] {
        assert!(matches!(parse(s.as_bytes()), Command::Run(..)));
    }
    let frame = Frame {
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
        ..Frame::default()
    };
    let mut line = String::new();
    frame.write(&mut line).unwrap();
    assert_eq!(line, include_str!("rust1.txt"));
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
