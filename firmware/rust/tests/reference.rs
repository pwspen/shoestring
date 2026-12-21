use xdrive_control::{current::*, model::Motor};
#[test]
fn servo7_current() {
    let rows: Vec<_> = include_str!("servo7.txt").lines().collect();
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
fn servo7_motion() {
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
                hold: 0.1,
                max_speed: TAU / 6.,
                acceleration: TAU / 2.,
                response_ms: 500,
                observer_hz: 10,
                gain: 148.,
            },
        )
        .unwrap();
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
                for (actual, expected) in [request, m.speed(), m.disturbance()].iter().zip(&a[2..])
                {
                    assert!(
                        (actual - expected).abs() < 0.0001,
                        "mode {mode} at {ms} ms, got {actual}, expected {expected}"
                    );
                }
                assert_eq!(m.blocked(), a[5] != 0.);
            }
        }
    }
    assert!(rows.next().is_none());
}
