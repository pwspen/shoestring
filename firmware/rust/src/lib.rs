//! XDrive Mini control math shared by host simulations and the paired bench.
#![no_std]
#![forbid(unsafe_code)]

pub mod balance;
pub mod balance_coefficients;
pub mod bench;
pub mod command;
pub mod current;
pub mod dfu;
pub mod driver;
pub mod encoder;
pub mod experiment;
pub use encoder::encoder;
pub mod learning;
pub mod limits;
pub mod model;
pub mod motion;
pub mod oscillation;
pub mod protection;
pub mod protocol;
pub mod rehearsal;
pub mod telemetry;
pub mod timing;
pub mod trajectory;

pub const HZ: u32 = limits::clock::TICKS_PER_S as u32;
const _: () = assert!(
    timing::MHZ * 1_000_000 / (2 * current::TOP as u32) == HZ,
    "clock.ticks_per_s is fixed by the PWM timer"
);
pub const DT: f32 = 1. / HZ as f32;
// Device ticks, measurements and protection stay on the PWM carrier.
pub const FOC_DIV: u32 = 2; // fixed: current loop on every second carrier, 10 kHz
pub const FOC_DT: f32 = DT * FOC_DIV as f32;
pub const MOTION_DIV: u32 = 20; // fixed: motion loop at 1 kHz
pub const MOTION_DT: f32 = DT * MOTION_DIV as f32;
pub const COUNTS: i32 = 16384; // fixed: MT6701 14-bit rotor encoder
pub const RAD_PER_COUNT: f32 = core::f32::consts::TAU / COUNTS as f32;

#[derive(Debug, PartialEq, Eq, Copy, Clone)]
pub enum Fault {
    Config,
    Encoder,
    Bus,
    Phase,
    Vector,
    Axis,
    Request,
    Voltage,
    Pwm,
    Speed,
    Travel,
    TrackD,
    ExcessQ,
    Response,
    Exposure,
    Decay,
    Late,
    Deadline,
    Stale,
    Driver,
    Gain,
    Offset,
    Noise,
    Gate,
    Aperture,
    Command,
    Timeout,
    Usb,
    Unchecked,
    NoHigh,
    Spi,
    Watchdog,
    EncoderStart,
    EncoderPins,
    Capture,
    Estimate,
}

/// The paired motor has negative encoder direction.
pub fn displacement(previous: u16, next: u16) -> i32 {
    (i32::from(previous) - i32::from(next) + COUNTS / 2).rem_euclid(COUNTS) - COUNTS / 2
}
