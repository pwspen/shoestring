use xdrive_control::{
    Fault, RAD_PER_COUNT,
    command::{Command, lab, parse},
    experiment::{Experiment, Input},
    limits,
    model::Motor,
    motion::{Config, Feedback, Goal, Motion},
};

const SLEW: f32 = limits::milli(limits::motion::SLEW_MA_PER_MS);
const START: &str = "LAB RUST1 50001 2 0 200 3000 480 30000 550 1150 480 160 180 10000 5968 500 10 14900 100 0 20 1000 600 100 100 10000 9 100 100 100 2000 1 8 100 73 100 100 100";

fn setup(which: u32) -> Experiment {
    let line = START.replace("100 0 20", &format!("100 {which} 20"));
    Experiment::new(lab(line.as_bytes()).unwrap().1, 0.)
}

fn controller() -> Motion {
    Motion::new(
        Motor::BENCH,
        Config {
            goal: Goal::Position {
                target: 0.,
                travel: 0.17,
            },
            peak: 0.2,
            sustained: 0.1,
            max_speed: 0.314,
            acceleration: 0.5,
            response_ms: 500,
            initial_speed: 0.,
            observer_hz: 10,
            gain: 149.,
        },
    )
    .unwrap()
}

#[test]
fn lab_is_not_a_run_and_rejects_invalid_envelopes() {
    assert!(matches!(parse(START.as_bytes()), Command::Invalid));
    for line in [
        START.replace("2 0 200", "2 1 200"),
        START.replace("100 0 20", "100 5 20"),
        START.replace("1000 600", "1000 0"),
        START.replace("100 2000 1", "100 150 1"),
        format!("{START} 1"),
    ] {
        assert!(lab(line.as_bytes()).is_none(), "{line}");
    }
    // No playground ceilings beyond the hardware ones.
    for line in [
        START.replace("200 3000", "1000 30000"),
        START.replace("2000 1 8", "2000 9 8"),
        START.replace("480 30000", "480 0"),
    ] {
        assert!(lab(line.as_bytes()).is_some(), "{line}");
    }
    for s in ["PUSH 1 2 0 1 1", "PUSH 1 2 1 0 5", "PUSH 1 2 1 6 1"] {
        assert!(matches!(parse(s.as_bytes()), Command::Invalid));
    }
}

#[test]
fn shadow_estimates_match_python_reference() {
    // Observer Lab, +1 count at rest, 149 rad/s²/A, σ .6 counts, walk 1 mA.
    for i in 0..5 {
        let mut x = setup(i);
        let state = x.observe(1, 0.).unwrap();
        for (value, expected) in x
            .reading
            .estimates
            .into_iter()
            .zip([72, 529, 1401, 20607, 20607])
        {
            assert!((value - expected).abs() <= 1);
        }
        assert!((state[2] / 149. * 1e6 - x.reading.estimates[i as usize] as f32).abs() < 1.1);
    }
}

#[test]
fn repeated_heartbeat_does_not_restart_a_pulse_and_stale_drag_expires() {
    let mut x = setup(0);
    let pulse = Input::new(1, 1, -20).unwrap();
    for t in 0..250 {
        x.update(pulse).unwrap();
        assert_eq!(x.demand(0.) != 0., t < 100);
    }
    x.update(Input::new(2, 2, 10).unwrap()).unwrap();
    assert!(x.update(pulse).is_err());
    for _ in 0..120 {
        assert!(x.demand(0.) > 0.);
    }
    assert_eq!(x.demand(0.), 0.);
    assert!(x.update(Input::new(2, 2, 10).unwrap()).is_err());
    x.update(Input::new(3, 0, 0).unwrap()).unwrap();
    assert_eq!(x.demand(0.), 0.);
}

#[test]
fn finite_profiles_repeat_and_are_bounded() {
    for kind in 3..=5 {
        let mut x = setup(0);
        let mut profile = |id| {
            (0..2100)
                .map(|_| {
                    x.update(Input::new(id, kind, 40).unwrap()).unwrap();
                    x.demand(0.)
                })
                .collect::<Vec<_>>()
        };
        let signal = profile(1);
        assert_eq!(signal, profile(2));
        assert!(signal.iter().all(|v| v.abs() < 0.04001));
        assert!(signal.iter().any(|v| *v < -0.01));
        assert!(signal[2000..].iter().all(|v| *v == 0.));
    }
}

#[test]
fn masking_follows_slew_and_never_blinds_the_current_guard() {
    let mut x = setup(0);
    let mut motion = controller();
    x.update(Input::new(1, 1, 50).unwrap()).unwrap();
    let mut w = Feedback::default();
    let a = motion.step_with(w, Some(&mut x)).unwrap();
    assert!((a - SLEW).abs() < 1e-6);
    w.mean_q = a;
    motion.step_with(w, Some(&mut x)).unwrap();
    assert!(x.reading.estimates.iter().all(|v| *v == 0));
    assert_eq!(x.reading.masked, limits::motion::SLEW_MA_PER_MS * 1000);
    w.rail_samples = 1;
    motion.step_with(w, Some(&mut x)).unwrap();
    assert_eq!(x.mask(), 0.);
    w.mean_q = 7.001;
    assert_eq!(motion.step_with(w, Some(&mut x)), Err(Fault::Request));
}

#[test]
fn all_active_observers_close_the_loop_on_an_ideal_inertia() {
    for which in 0..5 {
        let mut motion = controller();
        let mut x = setup(which);
        let (mut angle, mut speed, mut current, mut previous) = (0_f32, 0_f32, 0_f32, 0);
        for t in 0..3000 {
            if t % 20 == 0 {
                x.update(Input::new(1, 1, 10).unwrap()).unwrap();
            }
            angle += speed * 0.001 + 0.5e-6 * 149. * current;
            speed += 0.001 * 149. * current;
            let counts = (angle * 8. / RAD_PER_COUNT).round() as i32;
            let w = Feedback {
                mean_q: current,
                counts: counts - previous,
                ..Default::default()
            };
            previous = counts;
            let next = motion.step_with(w, Some(&mut x)).unwrap();
            assert!(next.abs() <= 0.2 && (next - current).abs() < SLEW + 1e-5);
            current = next;
        }
        assert!(
            x.reading.peak > 0 && x.reading.recovery >= 0 && angle.abs() < 0.002,
            "{which} {angle}"
        );
    }
}
