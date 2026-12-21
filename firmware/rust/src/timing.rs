//! DWT cycles relative to the TIM1 trigger, including ADC and ISR latency.
use crate::Fault;
pub const MHZ: u32 = 168;
pub const PERIOD: u32 = 50 * MHZ;
pub const TRIGGER: u32 = 3600;

pub fn latency(down: bool, counter: u32) -> Result<u32, Fault> {
    if !down || counter > 4200 {
        return Err(Fault::Deadline);
    }
    let delay = PERIOD - counter - TRIGGER;
    if delay > 12 * MHZ {
        return Err(Fault::Deadline);
    }
    Ok(delay)
}
pub fn interval(previous: u32, now: u32) -> Result<(), Fault> {
    if now.wrapping_sub(previous).abs_diff(PERIOD) > 3 * MHZ {
        Err(Fault::Deadline)
    } else {
        Ok(())
    }
}
pub fn budget(compute: u32, total: u32) -> Result<(), Fault> {
    if compute > 43 * MHZ || total >= 46 * MHZ {
        Err(Fault::Late)
    } else {
        Ok(())
    }
}
