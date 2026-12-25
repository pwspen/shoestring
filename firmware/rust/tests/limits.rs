use xdrive_control::{
    Fault,
    current::{Config, Dq, Foc, Rotation, Sample},
    displacement, encoder,
    model::Motor,
    motion::Window,
    protection::{Exposure, Guard, Release, Stop},
    timing::{self, MHZ, PERIOD},
};

#[test]
fn brake_pulse_ends_before_the_next_sample() {
    // 84 MHz TIM2 upcounter, PWM2 active from CCR4 through ARR inclusive.
    assert_eq!(timing::BRAKE_COMPARE, 23 * 84);
    assert_eq!(timing::BRAKE_TICKS - timing::BRAKE_COMPARE, 2 * 84);
    assert_eq!(timing::brake_start(18 * MHZ), Ok(()));
    assert_eq!(timing::brake_start(18 * MHZ + 1), Err(Fault::Late));
}

#[test]
fn encoder_crc_and_status() {
    assert_eq!(displacement(0, 16383), 1);
    assert_eq!(displacement(16383, 0), -1);
    assert_eq!(encoder(0xffffff), Err(Fault::Encoder));
    // Independent polynomial division, including the all-zero frame.
    for payload in 0..1 << 18 {
        let mut crc = payload << 6;
        for bit in (0..18).rev() {
            if crc & (64 << bit) != 0 {
                crc ^= 0x43 << bit;
            }
        }
        let wire = payload << 6 | crc;
        let expected = if payload & 11 == 0 {
            Ok((payload >> 4) as u16)
        } else {
            Err(Fault::Encoder)
        };
        assert_eq!(encoder(wire), expected);
        if payload % 1024 == 0 {
            for bit in 0..24 {
                assert_eq!(encoder(wire ^ (1 << bit)), Err(Fault::Encoder));
            }
        }
    }
}

#[test]
fn trigger_and_wrapping_timestamps() {
    assert_eq!(timing::latency(true, 3936), Ok(864));
    assert_eq!(timing::latency(false, 3936), Err(Fault::Deadline));
    assert_eq!(timing::latency(true, 2783), Err(Fault::Deadline));
    let t = u32::MAX - 20;
    assert_eq!(timing::interval(t, t.wrapping_add(PERIOD)), Ok(()));
    assert_eq!(timing::interval(0, 2 * PERIOD), Err(Fault::Deadline));
    assert_eq!(timing::budget(43 * MHZ, 46 * MHZ - 1), Ok(()));
    assert_eq!(timing::budget(43 * MHZ + 1, 45 * MHZ), Err(Fault::Late));
    assert_eq!(timing::budget(42 * MHZ, 46 * MHZ), Err(Fault::Late));
}
#[test]
fn both_current_offsets_are_required_to_start() {
    for bad in [f32::NAN, 1791., 2305.] {
        for zero in [[bad, 1961.], [1999., bad]] {
            let cfg = Config {
                zero,
                ..Config::SYNTHETIC
            };
            assert!(matches!(Foc::new(Motor::BENCH, cfg), Err(Fault::Config)));
        }
    }
}

#[test]
fn current_gain_bounds_and_voltage_saturation() {
    let cfg = Config::SYNTHETIC;
    // Any positive P and non-negative I. Voltage saturation bounds the output.
    for (kp, ki) in [(0., 0.), (f32::NAN, 0.), (0.01, -1.), (0.01, f32::INFINITY)] {
        assert!(matches!(
            Foc::new(Motor::BENCH, Config { kp, ki, ..cfg }),
            Err(Fault::Config)
        ));
    }
    let input = Sample {
        rotor: 0,
        b: 2048,
        c: 2048,
        bus: 1567,
    };
    for (kp, ki) in [(0.01, 0.), (100., 10000.)] {
        let mut foc = Foc::new(Motor::BENCH, Config { kp, ki, ..cfg }).unwrap();
        for target in [0.2, -0.2] {
            assert!(!foc.step(input, target).unwrap().updated);
            let out = foc.step(input, target).unwrap();
            assert!(out.voltage.q.abs() <= cfg.volts.q);
            assert!(out.voltage.q * target > 0.);
            assert!(out.duty.iter().all(|n| (1320..=2880).contains(n)));
        }
    }
}

#[test]
fn asymmetric_pwm_preserves_line_voltages_and_sampling_window() {
    use std::f32::consts::TAU;
    for bus in [21., 24., 26.] {
        let tick = bus / 4200.;
        let radius = 2710. * tick / 3_f32.sqrt();
        for count in 0..16384 {
            let rot = Rotation::new(TAU * count as f32 / 16384.);
            for fraction in [0., 0.5, 1558. / 2710., 0.8, 1.] {
                let v = Dq {
                    d: -0.6 * radius * fraction,
                    q: 0.8 * radius * fraction,
                };
                let phases = rot.phases(v);
                let duty = rot.modulate(v, bus).unwrap();
                let low = *duty.iter().min().unwrap();
                let high = *duty.iter().max().unwrap();
                assert!(low >= 169 && u32::from(high) + 720 <= timing::TRIGGER);
                if fraction <= 1558. / 2710. {
                    assert!((low + high).abs_diff(4200) <= 1);
                } else {
                    assert_eq!(high, 2879);
                }
                for (i, j) in [(0, 1), (1, 2), (2, 0)] {
                    let line = (f32::from(duty[i]) - f32::from(duty[j])) * tick;
                    assert!((line - (phases[i] - phases[j])).abs() <= tick * 1.001);
                }
            }
        }
    }
}

#[test]
fn saturated_pi_tracks_bus_and_recovers_applied_voltage() {
    for d in [0.1, 9.69] {
        let mut foc = Foc::new(
            Motor::BENCH,
            Config {
                volts: Dq { d, q: 9.69 },
                kp: 100.,
                ki: 0.,
                ..Config::SYNTHETIC
            },
        )
        .unwrap();
        for bus in 1372..=1698 {
            let volts = f32::from(bus) * 3.3 * 19. / 4095.;
            let limit = volts * 2710. / (4200. * 3_f32.sqrt()) * 9.69 / d.hypot(9.69);
            for sign in [-1., 1.] {
                let sample = Sample {
                    b: 2048,
                    c: 2048,
                    rotor: bus * 9,
                    bus,
                };
                assert!(!foc.step(sample, sign * 0.2).unwrap().updated);
                let out = foc.step(sample, sign * 0.2).unwrap();
                assert_eq!(out.q_margin, 0.);
                assert!((out.voltage.q - sign * limit).abs() < 0.00001);
                let angle = -f32::from(sample.rotor)
                    * f32::from(Motor::BENCH.pairs)
                    * std::f32::consts::TAU
                    / 16384.
                    - Config::PAIRED_OFFSET;
                let applied = Rotation::new(angle).applied(out.duty, volts);
                assert!((applied.q - out.voltage.q).abs() < volts / 4200.);
                assert!(applied.d.abs() < volts / 4200.);
            }
        }
    }
}

#[test]
fn hard_limits_precede_output() {
    let mut foc = Foc::new(Motor::BENCH, Config::SYNTHETIC).unwrap();
    let input = Sample {
        rotor: 0,
        b: 2048,
        c: 2048,
        bus: 1567,
    };
    for bus in [1371, 1699] {
        assert_eq!(
            foc.step(Sample { bus, ..input }, 0.).unwrap_err(),
            Fault::Bus
        );
    }
    for q in [0.21, f32::NAN, -0.3] {
        assert_eq!(foc.step(input, q).unwrap_err(), Fault::Request);
    }
    assert_eq!(
        foc.step(Sample { b: 2150, ..input }, 0.).unwrap_err(),
        Fault::Phase
    );
    let out = foc.step(input, 0.).unwrap();
    let mut w = Window::new(0).unwrap();
    assert!(matches!(w.sample(25, &out, 0.), Err(Fault::Encoder)));
    for bus in [0., -24., f32::NAN, f32::INFINITY] {
        assert_eq!(
            Rotation::new(0.).modulate(Dq::default(), bus),
            Err(Fault::Pwm)
        );
    }
    assert_eq!(
        Rotation::new(0.).modulate(Dq { d: 11., q: 0. }, 24.),
        Err(Fault::Pwm)
    );
    let mut high = Foc::new(
        Motor::BENCH,
        Config {
            peak: 7.,
            ..Config::SYNTHETIC
        },
    )
    .unwrap();
    assert_eq!(
        high.step(
            Sample {
                b: 2360,
                c: 1736,
                ..input
            },
            0.
        )
        .unwrap_err(),
        Fault::Vector
    );
}
#[test]
fn current_faults_require_sustained_evidence() {
    use xdrive_control::limits::{milli, protection as p};
    let request = 1.6 * milli(p::RESPONSE_MIN_MA);
    let weak = 0.99 * request / p::RESPONSE_RATIO as f32;
    for (request, q, d, expected) in [
        (request, weak, 0., Fault::Response),
        (-request, -weak, 0., Fault::Response),
        (0., milli(p::EXCESS_Q_MA + 1), 0., Fault::ExcessQ),
        (0., 0., -milli(p::TRACK_D_MA + 1), Fault::TrackD),
    ] {
        let mut guard = Guard::default();
        let mut heat = Exposure::default();
        let mut step = |r, q, d| guard.sample(&mut heat, 0.2, r, Dq { q, d });
        for _ in 1..p::PERSIST_SAMPLES {
            step(request, q, d).unwrap();
        }
        step(0., 0., 0.).unwrap();
        for _ in 1..p::PERSIST_SAMPLES {
            step(request, q, d).unwrap();
        }
        assert_eq!(step(request, q, d), Err(expected));
    }
}
#[test]
fn response_boundary_and_reversal() {
    let mut guard = Guard::default();
    let mut heat = Exposure::default();
    for _ in 0..199 {
        guard.sample(&mut heat, 0.1, -0.4, Dq::default()).unwrap();
    }
    for _ in 0..400 {
        guard
            .sample(&mut heat, 0.1, 0.4, Dq { q: 0.1, d: 0. })
            .unwrap();
    }
}
#[test]
fn heat_survives_a_new_run_and_cools_only_when_off() {
    let mut heat = Exposure::default();
    let i = Dq { d: 0., q: 1.5 };
    for _ in 0..2 {
        let mut guard = Guard::default();
        for _ in 0..4999 {
            guard.sample(&mut heat, 0.5, 1.5, i).unwrap();
        }
        if heat.fraction() > 0.5 {
            guard.sample(&mut heat, 0.5, 1.5, i).unwrap();
            assert_eq!(guard.sample(&mut heat, 0.5, 1.5, i), Err(Fault::Exposure));
        }
    }
    assert_eq!(heat.fraction(), 1.);
    for _ in 0..20000 {
        heat.idle();
    }
    assert!((heat.fraction() - 0.98334).abs() < 0.00001);
}
#[test]
fn release_waits_for_quiet_and_checks_tail_rms() {
    let mut stop = Release::default();
    assert_eq!(stop.sample(1., Dq::default()), Ok(Stop::Ramp(0.98)));
    for _ in 0..39 {
        assert_eq!(stop.sample(0., Dq::default()), Ok(Stop::Ramp(0.)));
    }
    assert_eq!(stop.sample(0., Dq::default()), Ok(Stop::Off));
    for (q, result) in [(0.15, Err(Fault::Decay)), (0.08, Ok(Stop::OffWithNoise))] {
        let mut stop = Release::default();
        let i = Dq { d: 0.08, q };
        for _ in 0..599 {
            assert_eq!(stop.sample(0., i), Ok(Stop::Ramp(0.)));
        }
        assert_eq!(stop.sample(0., i), result);
    }
}

#[test]
fn encoder_startup_requires_an_uninterrupted_window_then_trips_immediately() {
    use xdrive_control::encoder::Startup;
    let mut boot = Startup::default();
    for _ in 0..19 {
        assert_eq!(boot.sample(0xffffff), Ok(None));
    }
    for _ in 0..19 {
        assert_eq!(boot.sample(0), Ok(None));
    }
    assert_eq!(boot.sample(1), Ok(None)); // bad CRC resets the streak
    for _ in 0..19 {
        assert_eq!(boot.sample(0), Ok(None));
    }
    assert_eq!(boot.sample(0), Ok(Some(0)));
    assert_eq!(boot.sample(0xffffff), Err(Fault::Encoder));
    assert_eq!(boot.sample(1), Err(Fault::Encoder));
}

#[test]
fn encoder_startup_has_a_fixed_deadline_even_with_valid_frames() {
    use xdrive_control::encoder::Startup;
    for settle in [false, true] {
        let mut boot = Startup::default();
        for i in 1..=1980 {
            let word = if i % 2 == 0 { 0xffffff } else { 0 };
            assert_eq!(boot.sample(word), Ok(None));
        }
        for _ in 0..19 {
            assert_eq!(boot.sample(0), Ok(None));
        }
        if settle {
            assert_eq!(boot.sample(0), Ok(Some(0)));
        } else {
            assert_eq!(boot.sample(0xffffff), Err(Fault::EncoderStart));
        }
    }
}

#[test]
fn first_carrier_holds_duty_and_second_uses_fresh_current() {
    let mut foc = Foc::new(Motor::BENCH, Config::SYNTHETIC).unwrap();
    let sample = Sample {
        rotor: 0,
        b: 2048,
        c: 2048,
        bus: 1567,
    };
    let first = foc.step(sample, 0.).unwrap();
    assert!(!first.updated);
    assert_eq!(first.duty, [2100; 3]);
    let second = foc.step(Sample { b: 2054, ..sample }, 0.).unwrap();
    assert!(second.updated);
    assert_ne!(second.duty, first.duty);
    let held = foc.step(sample, 0.1).unwrap();
    assert!(!held.updated);
    assert_eq!(held.duty, second.duty);
    assert_ne!(held.current.q, second.current.q);
    let next = foc.step(sample, 0.1).unwrap();
    assert!(next.updated);
    assert_ne!(next.duty, held.duty);
}

#[test]
fn pwm_handoff_uses_the_same_rising_window_for_different_setup_costs() {
    // Vary completion across both slopes and the trough. Simulate different
    // polling offsets relative to the timer, including DWT read overhead.
    for ready in 3000u32..=6600 {
        let mut elapsed = ready;
        let count = timing::pwm_handoff(|| {
            let down = elapsed < 4800;
            let count = elapsed.abs_diff(4800);
            let sample = (count, down, elapsed + 12);
            elapsed += 25;
            sample
        })
        .unwrap();
        assert!((1920..1945).contains(&count));
    }
}

#[test]
fn pwm_handoff_fails_closed_on_missed_window_or_timer_error() {
    let run = |samples: &[(u32, bool, u32)]| {
        let mut times = samples.iter().copied();
        timing::pwm_handoff(|| times.next().expect("must abort within this carrier"))
    };
    // Even a good timer position is too late without the initial dead time.
    assert_eq!(run(&[(1920, false, 6730)]), Err(Fault::Late));
    let ready = (1500, false, 6310);
    assert_eq!(run(&[ready, (1920, false, 6730)]), Ok(1920));
    assert_eq!(
        run(&[ready, (1920, true, 6730), (1840, true, 6810)]),
        Err(Fault::Late)
    );
    assert_eq!(run(&[ready, (1500, false, 6810)]), Err(Fault::Late));
    assert_eq!(run(&[ready, (2100, false, 6750)]), Err(Fault::Deadline));
    assert_eq!(run(&[ready, (1920, false, 6500)]), Err(Fault::Deadline));
    assert_eq!(
        run(&[ready, (1920, false, 6720 + PERIOD)]),
        Err(Fault::Late)
    );
}
