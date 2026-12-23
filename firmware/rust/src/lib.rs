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
pub mod model;
pub mod motion;
pub mod oscillation;
pub mod protection;
pub mod rehearsal;
pub mod telemetry;
pub mod timing;

pub const HZ: u32 = 20_000;
pub const DT: f32 = 1. / HZ as f32;
// Device ticks, measurements and protection stay on the PWM carrier.
pub const FOC_DIV: u32 = 2;
pub const FOC_DT: f32 = DT * FOC_DIV as f32;
pub const MOTION_DIV: u32 = 20;
pub const MOTION_DT: f32 = DT * MOTION_DIV as f32;
pub const COUNTS: i32 = 16384;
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
