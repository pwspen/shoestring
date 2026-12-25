use xdrive_control::{
    Fault,
    balance::Balance,
    balance_coefficients::{RUN_MS, SWING_MS},
};

#[test]
fn hanging_rehearsal_matches_python_and_settles() {
    let mut controller = Balance::new(0., 0., true);
    for ms in 1..=RUN_MS {
        let q = controller.step(0., 0., 0., 0.52).unwrap();
        if ms == SWING_MS {
            assert!((controller.upper() - 3.1352).abs() < 0.01);
            assert!((q - 0.0351).abs() < 0.05, "{q}");
        }
    }
    assert!((controller.upper() - core::f32::consts::PI).abs() < 0.01);
}

#[test]
fn failed_measurement_or_missed_swing_aborts() {
    for (angle, iq) in [(f32::NAN, 0.), (0., f32::INFINITY)] {
        assert_eq!(
            Balance::new(0., 0., false).step(angle, iq, 0., 0.52),
            Err(Fault::Estimate)
        );
    }
    let mut controller = Balance::new(0., 0., false);
    let mut q = 0.;
    for _ in 0..SWING_MS {
        match controller.step(0., q, q, 0.52) {
            Ok(next) => q = next.clamp(-1., 1.),
            Err(Fault::Capture) => return,
            Err(other) => panic!("{other:?}"),
        }
    }
    panic!("Stationary base missed the planned trajectory");
}

#[test]
fn synthetic_miss_does_not_bypass_live_capture_checks() {
    // A deliberately tiny tracking band catches even a one-count error.
    let band = 1e-6;
    let mut dry = Balance::new(0., 0., true);
    for _ in 0..RUN_MS {
        assert!(dry.step(0., 0., 0., band).unwrap().is_finite());
    }
    let mut live = Balance::new(0., 0., false);
    assert_eq!(live.step(0.01, 0., 0., band), Err(Fault::Capture));
}

#[test]
fn motor_only_adaptation_matches_python_under_persistent_error() {
    // Same encoder ramp, measured current and prior command as the Python
    // observer fixture. No upper-link data or synthetic plant in this path.
    let mut controller = Balance::new(0., 0., false);
    for ms in 1..=150 {
        let lower = -((ms * ms) as f32) * 0.000002;
        let q = controller.step(lower, -0.18, -0.2, 0.52).unwrap();
        let (angle, demand) = match ms {
            25 => (0.068801, -0.061168),
            75 => (0.097248, -0.454567),
            150 => (0.135171, -0.903247),
            _ => continue,
        };
        assert!((controller.upper() - angle).abs() < 0.0001);
        assert!((q - demand).abs() < 0.001);
    }
}
