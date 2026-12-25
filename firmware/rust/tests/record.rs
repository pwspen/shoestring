//! The ring between TIM2 and USB, and the record the dashboard decodes.
use xdrive_control::{
    bench::Report,
    current::Dq,
    limits::stream,
    model::Motor,
    motion::{Config, Feedback, Goal, Model, Motion},
    protocol::record as at,
    record::{Carrier, Record, Ring},
};

const SIZE: u32 = stream::RECORDS as u32;

fn numbered(n: u32) -> Record {
    [n; at::LEN]
}

#[test]
fn records_leave_in_order_and_a_full_ring_drops_the_newest() {
    let ring = Ring::new();
    assert_eq!((ring.len(), ring.pop()), (0, None));
    // Several times around, so that every cell is reused.
    for lap in 0..5 {
        for n in 0..SIZE {
            assert!(ring.push(numbered(lap * SIZE + n)));
        }
        assert!(!ring.push(numbered(u32::MAX)));
        assert_eq!(ring.len(), SIZE as usize);
        for n in 0..SIZE {
            assert_eq!(ring.pop(), Some(numbered(lap * SIZE + n)));
        }
        assert!(ring.is_empty());
    }
}

#[test]
fn a_reader_never_sees_half_a_record() {
    let ring = Ring::new();
    const COUNT: u32 = 200_000;
    std::thread::scope(|s| {
        s.spawn(|| {
            for n in 0..COUNT {
                while !ring.push(numbered(n)) {
                    std::thread::yield_now();
                }
            }
        });
        let mut next = 0;
        while next < COUNT {
            match ring.pop() {
                Some(record) => {
                    assert_eq!(record, numbered(next));
                    next += 1;
                }
                None => std::thread::yield_now(),
            }
        }
    });
}

/// `record.txt` holds one record as USB sends it and what it says by name.
/// The dashboard decodes the same file.
#[test]
fn the_record_matches_the_dashboard_fixture() {
    let config = Config {
        goal: Goal::Velocity(2.),
        peak: 1.,
        sustained: 0.5,
        max_speed: 5.,
        acceleration: 100.,
        initial_speed: 0.5,
        response_ms: 300,
        observer_hz: 10,
        gain: 40.,
        model: Model::new(0.5, [0.1, 0.02, 0.1, 0.03], 0.01, 16384),
    };
    let input = Feedback {
        counts: 12,
        mean_q: 0.125,
        ..Feedback::default()
    };
    let mut control = Motion::new(Motor::BENCH, config).unwrap();
    let request = control.step(input).unwrap();
    let report = Report {
        tick: 4_000_000_020,
        teach: -70_000,
        warnings: 64,
        bus: 1567,
        current: Dq { d: -0.03, q: 9. },
        voltage: Dq { d: -0.25, q: 1.5 },
        headroom: 2.75,
        ..Report::default()
    };
    let record = Carrier::new(&report).finish(&input, &control, request);
    let hex: String = record
        .iter()
        .flat_map(|word| word.to_le_bytes())
        .map(|byte| format!("{byte:02x}"))
        .collect();
    let fixture = include_str!("record.txt");
    assert_eq!(fixture.lines().next(), Some(hex.as_str()));
    let real = |i: usize| f32::from_bits(record[i]);
    for line in fixture.lines().skip(1) {
        let (name, value) = line.split_once(' ').unwrap();
        let value: f64 = value.parse().unwrap();
        let found = match name {
            "tick" => f64::from(record[at::TICK]),
            "flags" => f64::from(record[at::FLAGS]),
            "counts" => f64::from(record[at::COUNTS] as i32),
            "q" => f64::from(real(at::Q)),
            "d" => f64::from(real(at::D)),
            "q_voltage" => f64::from(real(at::Q_VOLTAGE)),
            "d_voltage" => f64::from(real(at::D_VOLTAGE)),
            "headroom" => f64::from(real(at::HEADROOM)),
            "bus" => f64::from(real(at::BUS)),
            "request" => f64::from(real(at::REQUEST)),
            "reference" => f64::from(real(at::REFERENCE)),
            "speed" => f64::from(real(at::SPEED)),
            "disturbance" => f64::from(real(at::DISTURBANCE)),
            "model" => f64::from(real(at::MODEL)),
            _ => panic!("{name} is not in the record"),
        };
        assert!((found - value).abs() < 1e-4, "{name}: {found}");
    }
    assert_eq!(fixture.lines().count(), 1 + at::LEN);
}
