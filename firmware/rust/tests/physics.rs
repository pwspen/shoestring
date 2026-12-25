//! The load equations against each other, energy and both precisions.
use xdrive_control::physics::{Drag, Load, Real, Turn};

/// The bench's double pendulum, from its dimensions.
const LOAD: Load<f64> = Load {
    inertia: 0.0366,
    gravity: 0.851,
    coupling: 0.01057,
    link_inertia: 0.00801,
    link_gravity: 0.2643,
    hinge: 0.,
};

fn turn<T: Real>(angle: f64, speed: f64) -> Turn<T> {
    Turn {
        angle: T::new(angle),
        speed: T::new(speed),
    }
}

fn single(l: Load<f64>) -> Load<f32> {
    Load {
        inertia: l.inertia as f32,
        gravity: l.gravity as f32,
        coupling: l.coupling as f32,
        link_inertia: l.link_inertia as f32,
        link_gravity: l.link_gravity as f32,
        hinge: l.hinge as f32,
    }
}

/// States spread over a full turn of both links at up to 10 rad/s.
fn states() -> impl Iterator<Item = [f64; 5]> {
    (0..500).map(|i| {
        let wave = |k: f64, size: f64| size * (i as f64 * k).sin();
        [
            wave(0.7, 3.1),
            wave(1.3, 10.),
            wave(2.1, 3.1),
            wave(2.9, 10.),
            wave(3.7, 2.),
        ]
    })
}

/// Classic Runge-Kutta on the full forward dynamics.
fn advance(load: Load<f64>, s: [f64; 4], torque: f64, dt: f64) -> [f64; 4] {
    let slope = |s: [f64; 4]| {
        let (shaft, link) = load.accelerate(turn(s[0], s[1]), turn(s[2], s[3]), torque);
        [s[1], shaft, s[3], link]
    };
    let moved = |k: [f64; 4], h: f64| std::array::from_fn(|i| s[i] + h * k[i]);
    let a = slope(s);
    let b = slope(moved(a, dt / 2.));
    let c = slope(moved(b, dt / 2.));
    let d = slope(moved(c, dt));
    std::array::from_fn(|i| s[i] + dt / 6. * (a[i] + 2. * b[i] + 2. * c[i] + d[i]))
}

#[test]
fn torque_and_acceleration_are_inverses() {
    for hinge in [0., 0.004] {
        let load = Load { hinge, ..LOAD };
        for [x, v, y, w, torque] in states() {
            let (shaft, link) = (turn(x, v), turn(y, w));
            let (accel, _) = load.accelerate(shaft, link, torque);
            assert!((load.torque(shaft, accel, link) - torque).abs() < 1e-12);
        }
    }
    let body = Load {
        coupling: 0.,
        link_inertia: 0.,
        link_gravity: 0.,
        ..LOAD
    };
    let (accel, link) = body.accelerate(turn(0.4, 1.), turn(0., 0.), 0.5);
    assert_eq!(link, 0.);
    assert!((body.inertia * accel + body.gravity * 0.4_f64.sin() - 0.5).abs() < 1e-12);
    assert_eq!(body.resting_inertia(), body.inertia);
}

#[test]
fn a_free_swing_keeps_its_energy() {
    let energy = |[x, v, y, w]: [f64; 4]| {
        0.5 * (LOAD.inertia * v * v + LOAD.link_inertia * w * w)
            + LOAD.coupling * (x - y).cos() * v * w
            - LOAD.gravity * x.cos()
            - LOAD.link_gravity * y.cos()
    };
    let mut s = [2., 0., -1., 0.];
    let start = energy(s);
    for _ in 0..20_000 {
        s = advance(LOAD, s, 0., 0.0005);
    }
    assert!(s[1].abs() + s[3].abs() > 0.1);
    assert!((energy(s) - start).abs() < 1e-6);
}

/// Largest error of the link angle when only the shaft is measured.
fn blind(dt: f64) -> f64 {
    let load = Load {
        hinge: 0.002,
        ..LOAD
    };
    let mut s = [0.; 4];
    let mut swing = load.swinging(turn(0., 0.), turn(0., 0.));
    let (mut furthest, mut worst) = (0_f64, 0_f64);
    for i in 0..(5. / dt) as usize {
        let torque = 0.3 * (i as f64 * dt * 4.).sin();
        let next = advance(load, s, torque, dt);
        // The mean speed over the interval, as an encoder gives it.
        swing = load.follow(turn(s[0], (next[0] - s[0]) / dt), swing, dt);
        s = next;
        furthest = furthest.max(s[2].abs());
        worst = worst.max((swing.angle - s[2]).abs());
    }
    assert!(furthest > 1., "{furthest}");
    worst
}

#[test]
fn the_link_follows_from_the_shaft_alone() {
    let (coarse, fine) = (blind(0.004), blind(0.001));
    assert!(fine < 1e-3, "{fine}");
    // Second order: a quarter of the step leaves a sixteenth of the error.
    assert!(fine < 0.08 * coarse, "{coarse} {fine}");
}

#[test]
fn both_precisions_agree() {
    let drag = Drag {
        sliding: 0.12,
        low_speed: 0.03,
        transition: 0.03,
        viscous: 0.02,
    };
    let small = Drag {
        sliding: 0.12_f32,
        low_speed: 0.03,
        transition: 0.03,
        viscous: 0.02,
    };
    let load = Load {
        hinge: 0.004,
        ..LOAD
    };
    for [x, v, y, w, torque] in states() {
        let rough = single(load);
        let near = |a: f64, b: f32, size: f64| {
            assert!((a - f64::from(b)).abs() < 2e-5 * size, "{a} {b}");
        };
        near(drag.torque(v), small.torque(v as f32), 1.);
        let big = load.accelerate(turn(x, v), turn(y, w), torque);
        let little = rough.accelerate(turn(x, v), turn(y, w), torque as f32);
        let size = 1. + big.0.abs() + big.1.abs();
        near(big.0, little.0, size);
        near(big.1, little.1, size);
        let swing = load.follow(turn(x, v), load.swinging(turn(x, v), turn(y, w)), 0.001);
        let tiny = rough.follow(turn(x, v), rough.swinging(turn(x, v), turn(y, w)), 0.001);
        near(swing.angle, tiny.angle, 1.);
        near(swing.momentum, tiny.momentum, 1.);
    }
}

#[test]
fn drag_opposes_motion_and_fades() {
    let drag = Drag {
        sliding: 0.1,
        low_speed: 0.05,
        transition: 0.03,
        viscous: 0.02,
    };
    assert_eq!(drag.torque(0.), 0.);
    for speed in [0.01, 0.3, 4.] {
        assert_eq!(drag.torque(-speed), -drag.torque(speed));
    }
    // Hand calculation at 2 rpm and well above it.
    let knee = std::f64::consts::TAU / 30.;
    let slow = 0.1 + 0.05 / std::f64::consts::E + 0.02 * knee;
    assert!((drag.torque(knee) - slow).abs() < 1e-5);
    assert!((drag.torque(4.) - 0.18).abs() < 1e-12);
}
