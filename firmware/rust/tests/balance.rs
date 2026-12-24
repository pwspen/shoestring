use xdrive_control::{Fault, balance::Balance};

// Independent f64 reference from pendulum.design and pendulum.gains.
// Upright lower link, upper released from 0.01 rad on the linear plant.
// Sample number (ms), estimated absolute upper radians and q command (A).
#[test]
fn matches_python_rehearsal() {
    let mut controller = Balance::new(0., 0., true);
    let mut q = 0.;
    let mut ms = 0;
    for (end, upper, command) in [
        (11, 0.002051344, 0.01560376),
        (20, 0.005348535, 0.04713829),
        (100, 0.003880881, 0.07568964),
        (499, -0.003053566, -0.03973805),
        (1000, 0.000941306, -0.01506935),
        (3000, 0.000001332, -0.000000292),
    ] {
        while ms < end {
            let next = controller.step(0., 0., q, 0.52).unwrap();
            q = next.clamp(q - 0.1, q + 0.1);
            ms += 1;
        }
        assert!(
            (controller.upper() - upper).abs() < 1e-5,
            "{ms} {}",
            controller.upper()
        );
        assert!((q - command).abs() < 1e-4, "{ms} {q}");
    }
}

#[test]
fn invalid_estimate_and_inferred_fall_abort() {
    for (angle, iq) in [(f32::NAN, 0.), (0., f32::INFINITY)] {
        assert_eq!(
            Balance::new(0., 0., false).step(angle, iq, 0., 0.52),
            Err(Fault::Estimate)
        );
    }
    let mut controller = Balance::new(0., 0., false);
    // Encoder step still inside travel but inconsistent with passive dynamics.
    assert_eq!(controller.step(0.03, 0., 0., 0.52), Err(Fault::Capture));
}

#[test]
fn measured_feedback_tracks_python_with_encoder_jitter() {
    let rad = xdrive_control::RAD_PER_COUNT / 8.;
    let mut controller = Balance::new(12. * rad, 0., false);
    let mut q = 0.;
    // Replay the f64 reference with alternating 12/13 counts and ±36 mA.
    for ms in 1..=12 {
        let angle = (12 + ms % 2) as f32 * rad;
        let measured = (ms % 7 - 3) as f32 * 0.012;
        q = controller
            .step(angle, measured, q, 0.52)
            .unwrap()
            .clamp(q - 0.1, q + 0.1);
    }
    assert!((controller.upper() - 0.02156463).abs() < 1e-5);
    assert!((q - 0.15525128).abs() < 1e-4);
}
