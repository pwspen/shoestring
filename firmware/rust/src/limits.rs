//! Every enforced limit, compiled from limits.toml by build.rs. Use these
//! instead of literals. A threshold that must stay in code carries a
//! `// fixed:` comment and appears in limits.md.
include!(concat!(env!("OUT_DIR"), "/limits.rs"));

use core::f32::consts::TAU;
use core::ops::RangeInclusive;

/// Inclusive range check for any integer USB field.
pub fn within(x: impl Into<i64>, [low, high]: [i32; 2]) -> bool {
    (i64::from(low)..=i64::from(high)).contains(&x.into())
}

/// Thousandths, for mA, mV and milli-scaled gains.
pub const fn milli(x: i32) -> f32 {
    x as f32 / 1000.
}

pub fn milli_range([low, high]: [i32; 2]) -> RangeInclusive<f32> {
    milli(low)..=milli(high)
}

/// Hundredths, for b0 in rad/s² per A.
pub fn centi_range([low, high]: [i32; 2]) -> RangeInclusive<f32> {
    low as f32 / 100.0..=high as f32 / 100.0 // unit: centi scale
}

pub const fn mdeg_rad(x: i32) -> f32 {
    x as f32 / 360000. * TAU
}

pub const fn mrpm_rad_s(x: i32) -> f32 {
    x as f32 / 60000. * TAU
}

pub fn mrpm_range([low, high]: [i32; 2]) -> RangeInclusive<f32> {
    mrpm_rad_s(low)..=mrpm_rad_s(high)
}

/// Absolute current ceiling in amperes and its square.
pub const MAX_A: f32 = milli(protection::MAX_CURRENT_MA);
pub const MAX_A2: f32 = MAX_A * MAX_A;

pub const fn ticks_per_ms() -> u32 {
    clock::TICKS_PER_S as u32 / 1000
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
        run::DURATION_MS[1] as u64 * (clock::TICKS_PER_S as u64 / 1000) <= u32::MAX as u64,
        "run.duration_ms overflows the tick counter"
    );
    assert!(
        offsets::SAMPLES as i64 <= u16::MAX as i64,
        "offsets.samples must fit u16"
    );
    assert!(
        session::KEEP_TIMEOUT_TICKS > session::COMMAND_AGE_TICKS,
        "session.keep_timeout_ticks must exceed command_age_ticks"
    );
    assert!(
        run::AXIS_MV[1] <= 9690, // fixed: 26 V × usable PWM span / (TOP × √3), current.rs
        "run.axis_mv above 9690 exceeds the PWM range at 26 V"
    );
    assert!(
        probe::LEVEL_SAMPLES as i64 * probe::LEVELS_MA.len() as i64 * 2 <= trace::SAMPLES as i64,
        "trace.samples must hold two probe periods"
    );
    assert!(
        crate::balance_coefficients::SLEW <= milli(balance::SLEW_MA_PER_MS),
        "pendulum.toml assembly.slew_a_ms exceeds balance.slew_ma_per_ms"
    );
    // Each Learn links sample packs its displacement into 12 signed bits.
    let mut i = 0;
    while i < learn::SAMPLE_RATES_HZ.len() {
        let rate = learn::SAMPLE_RATES_HZ[i];
        assert!(
            rate > 0 && 1000 % rate == 0,
            "learn.sample_rates_hz must divide 1 kHz"
        );
        assert!(
            (1000 / rate) * (motion::WINDOW_COUNTS - 1) < 2048, // fixed: 12-bit trace field
            "learn.sample_rates_hz too low for the 12-bit trace"
        );
        i += 1;
    }
};
