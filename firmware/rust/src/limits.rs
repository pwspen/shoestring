//! Hardware protections, compiled from limits.toml by build.rs. Use these
//! instead of literals. A threshold that must stay in code carries a
//! `// fixed:` comment and appears in limits.md. Per-run settings are not
//! limited here beyond being positive.
include!(concat!(env!("OUT_DIR"), "/limits.rs"));

use core::f32::consts::TAU;

/// Inclusive range check for any integer USB field.
pub fn within(x: impl Into<i64>, [low, high]: [i32; 2]) -> bool {
    (i64::from(low)..=i64::from(high)).contains(&x.into())
}

/// Thousandths, for mA, mV and milli-scaled gains.
pub const fn milli(x: i32) -> f32 {
    x as f32 / 1000.
}

pub const fn mdeg_rad(x: i32) -> f32 {
    x as f32 / 360000. * TAU
}

pub const fn mrpm_rad_s(x: i32) -> f32 {
    x as f32 / 60000. * TAU
}

/// Absolute current ceiling in amperes and its square.
pub const MAX_A: f32 = milli(protection::MAX_CURRENT_MA);
pub const MAX_A2: f32 = MAX_A * MAX_A;
pub const MAX_AXIS_V: f32 = milli(protection::MAX_AXIS_MV);

pub const fn ticks_per_ms() -> u32 {
    clock::TICKS_PER_S as u32 / 1000
}

/// Rotor counts in one 1 ms window at the speed trip, rounded up.
pub const fn window_counts() -> i32 {
    let counts = crate::COUNTS as i64 * crate::motion::GEAR as i64;
    let per_minute = 60_000_000; // unit: mrpm to revolutions per ms
    ((motion::SPEED_TRIP_MRPM as u64 * counts as u64).div_ceil(per_minute)) as i32
}

/// Learn links rates divide the 1 kHz loop and keep each sample's
/// displacement inside its signed 12-bit trace field.
pub const fn learn_rate(hz: i32) -> bool {
    hz > 0 && 1000 % hz == 0 && (1000 / hz) * (window_counts() - 1) < 2048 // fixed: 12-bit trace field
}

// Integer widths the limits must fit. Each stops the build with its reason.
const _: () = {
    let max = protection::MAX_CURRENT_MA as i64;
    assert!(
        40 * max * max < i32::MAX as i64,
        "protection.max_current_ma overflows the I²t accumulator"
    );
    assert!(
        protection::PERSIST_SAMPLES as i64 <= u16::MAX as i64
            && protection::RELEASE_SAMPLES as i64 <= u16::MAX as i64,
        "protection sample counts must fit u16"
    );
    assert!(
        protection::RELEASE_TAIL_SAMPLES < protection::RELEASE_SAMPLES
            && protection::RELEASE_QUIET_SAMPLES < protection::RELEASE_SAMPLES,
        "release windows must end before the release deadline"
    );
    assert!(
        offsets::SAMPLES >= crate::MOTION_DIV as i32 && offsets::SAMPLES as i64 <= u16::MAX as i64,
        "offsets.samples must cover a speed window and fit u16"
    );
    assert!(
        session::KEEP_TIMEOUT_TICKS > session::COMMAND_AGE_TICKS,
        "session.keep_timeout_ticks must exceed command_age_ticks"
    );
    assert!(
        protection::MAX_AXIS_MV <= 9690, // fixed: 26 V × usable PWM span / (TOP × √3), current.rs
        "protection.max_axis_mv above 9690 exceeds the PWM range at 26 V"
    );
    assert!(
        probe::LEVEL_SAMPLES as i64 * probe::LEVELS_MA.len() as i64 * 2 <= trace::SAMPLES as i64,
        "trace.samples must hold two probe periods"
    );
    assert!(
        window_counts() <= encoder::MAX_COUNTS_PER_CARRIER * crate::MOTION_DIV as i32,
        "motion.speed_trip_mrpm exceeds what the encoder check allows"
    );
};
