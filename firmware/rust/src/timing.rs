//! DWT cycles relative to the TIM1 trigger, including ADC and ISR latency.
use crate::Fault;
use crate::limits::timing as t;
pub const MHZ: u32 = 168; // unit: core clock
pub const PERIOD: u32 = 50 * MHZ; // unit: one 50 µs carrier in cycles
pub const TRIGGER: u32 = 3600; // unit: ADC trigger compare, timer ticks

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
