use xdrive_control::{current::*, model::Motor};
#[test]
fn reference_current() {
    let rows: Vec<_> = include_str!("current.txt").lines().collect();
    assert_eq!(rows.len(), 32);
    for group in rows.chunks(16) {
        let limit = group[0]
            .split_whitespace()
            .next()
            .unwrap()
            .parse::<f32>()
            .unwrap()
            / 1000.;
        let mut foc = Foc::new(
            Motor::BENCH,
            Config {
                peak: 3.,
                volts: Dq { d: limit, q: limit },
                zero: [2000., 1961.],
                ..Config::SYNTHETIC
            },
        )
        .unwrap();
        for line in group {
            let a: Vec<i32> = line
                .split_whitespace()
                .map(|s| s.parse().unwrap())
                .collect();
            let out = foc
                .step(
                    Sample {
                        rotor: a[1] as u16,
                        b: a[2] as u16,
                        c: a[3] as u16,
                        bus: a[4] as u16,
                    },
                    a[5] as f32 / 1000.,
                )
                .unwrap();
            let axes = [out.current.d, out.current.q, out.voltage.d, out.voltage.q]
                .map(|x| (1000. * x).round() as i32);
            for (result, expected) in axes.into_iter().chain(out.duty.map(i32::from)).zip(&a[6..]) {
                assert!(
                    result.abs_diff(*expected) <= 1,
                    "{line}: got {result} expected {expected}"
                );
            }
        }
    }
}

#[test]
fn reference_motion() {
    use std::f32::consts::TAU;
    use xdrive_control::motion::{Config, Feedback, Goal, Motion};
    let mut rows = include_str!("motion.txt").lines();
    for mode in [1, 2] {
        let goal = if mode == 1 {
            Goal::Velocity(5. * TAU / 60.)
        } else {
            Goal::Position {
                target: TAU / 720.,
                travel: TAU / 36.,
            }
        };
        let mut m = Motion::new(
            Motor::BENCH,
            Config {
                goal,
                peak: 0.2,
                sustained: 0.1,
                max_speed: TAU / 6.,
                acceleration: TAU / 2.,
                response_ms: 500,
                observer_hz: 10,
                gain: 148.,
            },
        )
        .unwrap();
        let mut reference_cut_ramp = false;
        for ms in 0..180 {
            let request = m
                .step(Feedback {
                    counts: match ms {
                        0..120 => 0,
                        120..160 => 3,
                        _ => -2,
                    },
                    mean_q: match ms {
                        0 => 0.,
                        1..120 => 0.04,
                        _ => -0.02,
                    },
                    rail_samples: if (140..150).contains(&ms) { 20 } else { 0 },
                    heat: 0.,
                })
                .unwrap();
            if ms % 10 == 0 || ms == 101 || ms == 179 {
                let a: Vec<f32> = rows
                    .next()
                    .unwrap()
                    .split_whitespace()
                    .map(|s| s.parse().unwrap())
                    .collect();
                assert_eq!((mode, ms), (a[0] as i32, a[1] as i32));
                // The archived controller cuts compensation while
                // blocked and permanently rebases its velocity ramp.
                let held = a[5] != 0.;
                reference_cut_ramp |= mode == 1 && held;
                if reference_cut_ramp {
                    let slope = TAU / 2.;
                    let ramp = |ms| (ms as f32 * 0.001 * slope).min(5. * TAU / 60.);
                    let v = ramp(ms + 1);
                    let accel = 1000. * (v - ramp(ms));
                    let expected = (accel + 7.824 * (v - a[3]) - a[4]) / 148.;
                    assert!((request - expected).abs() < 0.0001);
                } else if held {
                    // In these position rows SERVO7 clipped compensation
                    // to half its speed-based cap. Restore the missing part.
                    let old_cap = (TAU / 6.) * (TAU / 6.) * 10. / 148.;
                    let expected = a[2] - a[4] / 148. - 0.5 * old_cap;
                    assert!((request - expected).abs() < 0.0001);
                } else {
                    assert!((request - a[2]).abs() < 0.0001);
                }
                for (actual, expected) in [(m.speed(), a[3]), (m.disturbance(), a[4])] {
                    assert!(
                        (actual - expected).abs() < 0.0001,
                        "mode {mode} at {ms} ms, got {actual}, expected {expected}"
                    );
                }
                assert_eq!(m.constraints() & 4, 0);
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn every_rotor_count_matches_independent_trig() {
    use std::f64::consts::TAU;
    use xdrive_control::COUNTS;
    let motor = Motor::BENCH;
    for offset in [
        0.,
        Config::SYNTHETIC.electrical_offset,
        -6.275_f32,
        6.275_f32,
    ] {
        let cfg = Config {
            electrical_offset: offset,
            peak: 3.,
            ..Config::SYNTHETIC
        };
        let mut foc = Foc::new(motor, cfg).unwrap();
        // Equal B/C readings give a known alpha and zero beta. Recover the
        // unfiltered axes to test the actual fast path, including its offset.
        let alpha = -2. * 40. * 3.3 / (4095. * 0.04);
        let mut prev = Dq::default();
        let mut worst = 0.0_f64;
        for rotor in 0..COUNTS as u16 {
            let sample = Sample {
                rotor,
                b: 2088,
                c: 2088,
                bus: 1567,
            };
            let out = foc.step(sample, 0.).unwrap();
            let angle = -f64::from(rotor) * f64::from(motor.pairs) * TAU / f64::from(COUNTS)
                - f64::from(offset);
            let (sin, cos) = angle.sin_cos();
            let d = 3. * f64::from(out.current.d) - 2. * f64::from(prev.d);
            let q = 3. * f64::from(out.current.q) - 2. * f64::from(prev.q);
            worst = worst
                .max((d / alpha - cos).abs())
                .max((q / alpha + sin).abs());
            prev = out.current;
        }
        assert!(worst < 0.000002, "offset {offset}, error {worst}");
    }
}
