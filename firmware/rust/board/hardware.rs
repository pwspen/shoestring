//! XDrive Mini v1, STM32F405RG. TIM1 outputs are never connected to pins.
use cortex_m::peripheral::DWT;
use embassy_stm32::{
    pac::{ADC1, ADC2, ADC123_COMMON, GPIOA, GPIOB, GPIOC, RCC, SPI3, TIM1, TIM5},
    rcc::*,
    time::Hertz,
};
use xdrive_control::{
    current::TOP,
    encoder,
    timing::{MHZ, TRIGGER},
};

pub fn clocks() -> embassy_stm32::Config {
    let mut c = embassy_stm32::Config::default();
    c.rcc.hse = Some(Hse {
        freq: Hertz(8_000_000),
        mode: HseMode::Oscillator,
    });
    c.rcc.pll_src = PllSource::HSE;
    c.rcc.pll = Some(Pll {
        prediv: PllPreDiv::DIV8,
        mul: PllMul::MUL336,
        divp: Some(PllPDiv::DIV2),
        divq: Some(PllQDiv::DIV7),
        divr: None,
    });
    c.rcc.sys = Sysclk::PLL1_P;
    c.rcc.apb1_pre = APBPrescaler::DIV4;
    c.rcc.apb2_pre = APBPrescaler::DIV2;
    c
}

pub fn disabled() -> bool {
    GPIOB.idr().read().0 & 0xf000 == 0
        && GPIOA.idr().read().0 & 0x700 == 0
        && TIM1.ccer().read().0 == 0
        && TIM1.bdtr().read().0 == 0
}
fn selects_safe() -> bool {
    disabled() && GPIOA.idr().read().0 & (1 << 15) != 0 && GPIOC.idr().read().0 & (1 << 13) != 0
}
fn idle() -> bool {
    selects_safe() && GPIOB.idr().read().0 & 4 != 0 && GPIOC.idr().read().0 & (1 << 10) == 0
}
fn delay(n: u32) {
    let start = DWT::cycle_count();
    while DWT::cycle_count().wrapping_sub(start) < n {
        core::hint::spin_loop()
    }
}
fn spi_init() -> bool {
    RCC.apb1enr().modify(|w| w.set_spi3en(true));
    RCC.apb1rstr().modify(|w| w.set_spi3rst(true));
    RCC.apb1rstr().modify(|w| w.set_spi3rst(false));
    // Test the external pull-up on PC10 with open drain before routing SCK.
    GPIOC.bsrr().write(|w| w.0 = 1 << 10);
    GPIOC.otyper().modify(|w| w.0 |= 1 << 10);
    GPIOC
        .moder()
        .modify(|w| w.0 = (w.0 & !(15 << 20)) | (1 << 20));
    delay(20 * MHZ);
    if !selects_safe() || GPIOC.idr().read().0 & (1 << 10) == 0 {
        return false;
    }
    GPIOC.bsrr().write(|w| w.0 = 1 << 26);
    delay(5 * MHZ);
    if !idle() {
        return false;
    }
    // PC10 SCK, PC11 MISO. No MOSI, no driver transactions.
    GPIOC.afr(1).modify(|w| {
        w.set_afr(2, 6);
        w.set_afr(3, 6);
    });
    GPIOC.otyper().modify(|w| w.0 &= !(1 << 10));
    GPIOC.ospeedr().modify(|w| w.0 |= 10 << 20);
    GPIOC
        .moder()
        .modify(|w| w.0 = (w.0 & !(15 << 20)) | (10 << 20));
    // Mode 1, PCLK1/8, software NSS, master.
    SPI3.cr1()
        .write(|w| w.0 = 1 | 4 | (2 << 3) | (1 << 8) | (1 << 9));
    SPI3.cr1().modify(|w| w.0 |= 1 << 6);
    delay(2 * MHZ);
    idle()
}

fn wait(start: u32, mask: u32, wanted: u32) -> Option<()> {
    loop {
        let sr = SPI3.sr().read().0;
        if sr & 0x170 != 0 || DWT::cycle_count().wrapping_sub(start) >= 24 * MHZ {
            return None;
        }
        if sr & mask == wanted {
            return Some(());
        }
    }
}
fn transfer() -> Option<u32> {
    let start = DWT::cycle_count();
    GPIOB.bsrr().write(|w| w.0 = 1 << 18);
    delay(MHZ / 2);
    if !selects_safe() || GPIOB.idr().read().0 & 4 != 0 {
        return None;
    }
    let mut word = 0;
    let dr = SPI3.dr().as_ptr().cast::<u8>();
    for _ in 0..3 {
        wait(start, 2, 2)?;
        // SAFETY: only ADC accesses SPI3. This part requires byte-wide DR accesses.
        unsafe { dr.write_volatile(0) };
        wait(start, 1, 1)?;
        // SAFETY: RXNE is set and the SPI data frame is eight bits.
        word = (word << 8) | u32::from(unsafe { dr.read_volatile() });
    }
    wait(start, 0x82, 2)?;
    delay(MHZ);
    if !selects_safe() || GPIOB.idr().read().0 & 4 != 0 {
        return None;
    }
    Some(word)
}
pub fn rotor() -> Option<u16> {
    if !idle() {
        return None;
    }
    let word = transfer();
    GPIOB.bsrr().write(|w| w.0 = 4);
    if !idle() {
        return None;
    }
    encoder(word?).ok()
}

pub fn init() -> bool {
    RCC.apb2enr().modify(|w| {
        w.set_tim1en(true);
        w.set_adc1en(true);
        w.set_adc2en(true);
    });
    RCC.apb2rstr().modify(|w| {
        w.set_tim1rst(true);
        w.set_adcrst(true);
    });
    RCC.apb2rstr().modify(|w| {
        w.set_tim1rst(false);
        w.set_adcrst(false);
    });

    // TIM5 keeps running at 84 MHz during Embassy's WFE, unlike CYCCNT.
    RCC.apb1enr().modify(|w| w.set_tim5en(true));
    TIM5.arr().write_value(u32::MAX);
    TIM5.cr1().write(|w| w.0 = 1);

    if !spi_init() {
        return false;
    }

    // Analog PC0/PC1 and PA6. Center-aligned TIM1 with internal preloads
    // on channels 1..3, OC4REF rising at count 3600 as the injected trigger.
    GPIOC.moder().modify(|w| w.0 |= 15);
    GPIOA.moder().modify(|w| w.0 |= 3 << 12);
    TIM1.psc().write_value(0);
    TIM1.arr().write(|w| w.0 = u32::from(TOP));
    TIM1.ccr(3).write(|w| w.0 = TRIGGER);
    TIM1.cr1().write(|w| w.0 = 1 << 5);
    TIM1.ccmr_output(0).write(|w| w.0 = 0x6868);
    TIM1.ccmr_output(1).write(|w| w.0 = (7 << 12) | 0x68);
    TIM1.cr2().write(|w| w.0 = 7 << 4);
    TIM1.egr().write(|w| w.0 = 1);
    TIM1.rcr().write(|w| w.0 = 1);
    TIM1.sr().write(|w| w.0 = 0);
    ADC123_COMMON.ccr().write(|w| w.0 = 1 << 16);
    ADC1.cr1().write(|w| w.0 = 1 << 8);
    ADC1.jsqr()
        .write(|w| w.0 = (1 << 20) | (10 << 10) | (6 << 15));
    ADC2.jsqr().write(|w| w.0 = 11 << 15);
    ADC1.smpr1().write(|w| w.0 = 2);
    ADC2.smpr1().write(|w| w.0 = 2 << 3);
    ADC1.smpr2().write(|w| w.0 = 3 << 18);
    const INJECTED: u32 = (1 << 16) | (1 << 20) | 1;
    ADC2.cr2().write(|w| w.0 = INJECTED);
    ADC1.cr2().write(|w| w.0 = INJECTED);
    delay(10 * MHZ);
    ADC1.sr().write(|w| w.0 = 0);
    ADC2.sr().write(|w| w.0 = 0);
    ADC1.cr1().modify(|w| w.0 |= 1 << 7);
    disabled()
        && ADC1.cr2().read().0 == INJECTED
        && ADC2.cr2().read().0 == INJECTED
        && ADC1.cr1().read().0 == 0x180
        && TIM1.ccr(3).read().0 == TRIGGER
}
