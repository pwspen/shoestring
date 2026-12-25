//! Mini V1.0 JP3 connects the switch node to PGND through the resistor.
//! It pulls the node low for bootstrap recharge. Never turn on AUX_L.
use cortex_m::peripheral::DWT;
use embassy_stm32::pac::{GPIOB, RCC, TIM2, timer::vals::Ocm};
use xdrive_control::{Fault, timing};

pub fn init() {
    RCC.apb1enr().modify(|w| w.set_tim2en(true));
    RCC.apb1rstr().modify(|w| w.set_tim2rst(true));
    RCC.apb1rstr().modify(|w| w.set_tim2rst(false));
    // The motion handler uses the NVIC vector by software pend only.
    TIM2.dier().write(|w| w.0 = 0);
    TIM2.arr().write_value(timing::BRAKE_TICKS - 1);
    TIM2.ccr(3).write_value(timing::BRAKE_COMPARE);
    TIM2.ccmr_output(1).write(|w| w.set_ocm(1, Ocm::PWM_MODE2));
    stop();
    // PB11 AF1 is TIM2_CH4. Keep the mux on GPIO low until powered PWM.
    GPIOB
        .afr(1)
        .modify(|w| w.0 = (w.0 & !(15 << 12)) | (1 << 12));
}

/// Called only after PB11 has been forced back to GPIO low.
pub fn stop() {
    TIM2.ccer().write(|w| w.0 = 0);
    TIM2.cr1().write(|w| w.set_opm(true));
    TIM2.egr().write(|w| w.set_ug(true));
}

/// Every one-shot must have ended before the next ADC interrupt.
pub fn quiet() -> bool {
    GPIOB.idr().read().0 & 0x0c00 == 0 && !TIM2.cr1().read().cen()
}

pub fn disabled() -> bool {
    !TIM2.cr1().read().cen() && TIM2.ccer().read().0 == 0
}

/// Exercise the same timer readback on Check and Run. Only a powered
/// handoff connects the channel to PB11.
pub fn prepare(powered: bool) -> Result<(), Fault> {
    if !disabled()
        || !TIM2.cr1().read().opm()
        || TIM2.cnt().read() != 0
        || TIM2.psc().read() != 0
        || TIM2.arr().read() != timing::BRAKE_TICKS - 1
        || TIM2.ccr(3).read() != timing::BRAKE_COMPARE
        || TIM2.ccmr_output(1).read().ocm(1) != Ocm::PWM_MODE2
        || TIM2.dier().read().0 != 0
    {
        return Err(Fault::Pwm);
    }
    if powered {
        TIM2.ccer().write(|w| w.set_cce(3, true));
        GPIOB
            .moder()
            .modify(|w| w.0 = (w.0 & !(3 << 22)) | (2 << 22));
    }
    Ok(())
}

pub fn pulse(start: u32, delay: u32) -> Result<(), Fault> {
    timing::brake_start(delay + DWT::cycle_count().wrapping_sub(start))?;
    TIM2.cr1().write(|w| {
        w.set_opm(true);
        w.set_cen(true);
    });
    Ok(())
}
