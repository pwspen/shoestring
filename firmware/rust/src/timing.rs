//! DWT cycles relative to the TIM1 trigger, including ADC and ISR latency.
use crate::Fault;
use crate::limits::timing as t;
pub const MHZ: u32 = 168; // unit: core clock
pub const PERIOD: u32 = 50 * MHZ; // unit: one 50 µs carrier in cycles
pub const TRIGGER: u32 = 3600; // unit: ADC trigger compare, timer ticks

// TIM2 counts for half a carrier at half the core clock. PWM2 is high
// only from compare through overflow, then stops at zero with the pin low.
pub const BRAKE_TICKS: u32 = PERIOD / 2 / 2;
const BRAKE_HIGH: u32 = 2 * (MHZ / 2); // fixed: 2 µs per 50 µs carrier for the 2 Ω brake
pub const BRAKE_COMPARE: u32 = BRAKE_TICKS - BRAKE_HIGH;
const _: () = assert!(BRAKE_COMPARE > 0 && BRAKE_HIGH > 0);

/// Leave the same quiet margin before the next ADC sample as the drive.
pub fn brake_start(elapsed: u32) -> Result<(), Fault> {
    budget(elapsed.saturating_add(2 * BRAKE_TICKS), 0)
}

pub fn latency(down: bool, counter: u32) -> Result<u32, Fault> {
    if !down || counter > u32::from(crate::current::TOP) {
        return Err(Fault::Deadline);
    }
    let delay = PERIOD - counter - TRIGGER;
    if delay > t::LATENCY_CYCLES as u32 {
        return Err(Fault::Deadline);
    }
    Ok(delay)
}
pub fn interval(previous: u32, now: u32) -> Result<(), Fault> {
    if now.wrapping_sub(previous).abs_diff(PERIOD) > t::JITTER_CYCLES as u32 {
        Err(Fault::Deadline)
    } else {
        Ok(())
    }
}
pub fn budget(compute: u32, total: u32) -> Result<(), Fault> {
    if compute > t::COMPUTE_CYCLES as u32 || total >= t::TOTAL_CYCLES as u32 {
        Err(Fault::Late)
    } else {
        Ok(())
    }
}

// TIM1 counts down through zero, then back up toward the next ADC trigger.
// Reserve the last 10 us of that carrier for routing, preloads and sampling.
const ROUTE_AT: u32 = 40 * MHZ; // unit: 40 us after OC4REF, CNT=1920 rising
const ROUTE_COUNT: u32 = ROUTE_AT - (PERIOD - TRIGGER);
const SETTLE: u32 = crate::current::DEAD_TICKS as u32;
const _: () = assert!(ROUTE_AT + SETTLE < t::COMPUTE_CYCLES as u32);

/// Wait only during PWM startup, with the phase pins still driven low.
/// The cycle counter bounds the wait independently of TIM1. Never roll a
/// missed handoff into a later carrier, even if TIM1 stalls or reverses.
#[inline(always)]
pub fn pwm_handoff(mut sample: impl FnMut() -> (u32, bool, u32)) -> Result<u32, Fault> {
    let mut first = true;
    loop {
        let (count, down, elapsed) = sample();
        if elapsed >= ROUTE_AT + SETTLE || (first && elapsed > ROUTE_AT - SETTLE) {
            return Err(Fault::Late);
        }
        first = false;
        if !down && count >= ROUTE_COUNT {
            if count >= ROUTE_COUNT + SETTLE || elapsed < ROUTE_AT {
                return Err(Fault::Deadline);
            }
            return Ok(count);
        }
    }
}
