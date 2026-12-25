//! XDrive Mini v1, STM32F405RG. Only the ADC handler enables the bridge.
use crate::brake;
use cortex_m::peripheral::DWT;
use embassy_stm32::{
    pac::{
        ADC1, ADC2, ADC123_COMMON, FLASH, GPIOA, GPIOB, GPIOC, GPIOD, IWDG, RCC, SPI3, TIM1, TIM5,
    },
    rcc::*,
    time::Hertz,
};
use xdrive_control::{
    Fault,
    current::{DEAD_TICKS, TOP},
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

pub fn pins_low() -> bool {
    GPIOB.idr().read().0 & 0xfc00 == 0 && GPIOA.idr().read().0 & 0x700 == 0
}

pub fn disabled() -> bool {
    pins_low() && brake::disabled() && TIM1.ccer().read().0 == 0 && TIM1.bdtr().read().0 == 0
}
fn selects_safe() -> bool {
    (GPIOB.idr().read().0 ^ GPIOB.odr().read().0) & 4096 == 0
        && GPIOA.idr().read().0 & (1 << 15) != 0
        && GPIOC.idr().read().0 & (1 << 13) != 0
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
    // PC10 SCK, PC11 MISO. PC12 is routed only during driver transactions.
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
        // fixed: SPI exchange times out after 24 µs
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
    // unit: three bytes per MT6701 frame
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
pub fn rotor_word() -> Result<u32, Fault> {
    if !idle() {
        return Err(Fault::Spi);
    }
    let word = transfer();
    GPIOB.bsrr().write(|w| w.0 = 4);
    delay(MHZ / 2);
    if !idle() {
        return Err(Fault::Spi);
    }
    word.ok_or(Fault::Spi)
}

pub fn init() -> Result<(), Fault> {
    // Embassy sets only the flash latency. Enable the F405 ART accelerator
    // before sampling, preserving all five wait states at 168 MHz.
    FLASH.acr().modify(|w| {
        w.set_icen(true);
        w.set_dcen(true);
        w.set_prften(true);
    });
    cortex_m::asm::dsb();
    cortex_m::asm::isb();
    let acr = FLASH.acr().read();
    // unit: five flash wait states at 168 MHz
    if !acr.icen() || !acr.dcen() || !acr.prften() || acr.latency().to_bits() != 5 {
        return Err(Fault::Config);
    }
    let before = DWT::cycle_count();
    cortex_m::asm::delay(32);
    if DWT::cycle_count() == before {
        return Err(Fault::Config);
    }
    GPIOC.moder().modify(|w| w.0 &= !(3 << 24));
    RCC.ahb1enr().modify(|w| w.set_gpioden(true));
    cortex_m::asm::dsb();
    GPIOD.moder().modify(|w| w.0 &= !(3 << 4));
    GPIOD.pupdr().modify(|w| w.0 = (w.0 & !(3 << 4)) | (1 << 4));
    GPIOA.afr(1).modify(|w| w.0 = (w.0 & !0xfff) | 0x111);
    GPIOB
        .afr(1)
        .modify(|w| w.0 = (w.0 & !(0xfff << 20)) | (0x111 << 20));
    GPIOA.ospeedr().modify(|w| w.0 |= 42 << 16);
    GPIOB.ospeedr().modify(|w| w.0 |= 42 << 26);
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

    brake::init();
    // Let the external encoder and supply settle with all nine outputs
    // low before testing the J4 pull-up. TIM1 and the watchdog are stopped.
    if !disabled() {
        return Err(Fault::Gate);
    }
    delay(100_000 * MHZ);
    if !spi_init() {
        return Err(Fault::EncoderPins);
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
    (disabled()
        && ADC1.cr2().read().0 == INJECTED
        && ADC2.cr2().read().0 == INJECTED
        && ADC1.cr1().read().0 == 0x180
        && TIM1.ccr(3).read().0 == TRIGGER)
        .then_some(())
        .ok_or(Fault::Config)
}

pub fn driver(word: u16) -> Option<u16> {
    if !idle() || GPIOB.idr().read().0 & 4096 == 0 {
        return None;
    }
    let start = DWT::cycle_count();
    GPIOC.afr(1).modify(|w| w.set_afr(4, 6));
    GPIOC.ospeedr().modify(|w| w.0 |= 2 << 24);
    GPIOC.moder().modify(|w| w.0 |= 2 << 24);
    GPIOC.bsrr().write(|w| w.0 = 1 << 29);
    delay(MHZ);
    let selected = || {
        GPIOC.idr().read().0 & 0x2400 == 0
            && GPIOA.idr().read().0 & 0x8000 != 0
            && GPIOB.idr().read().0 & 0x1004 == 0x1004
    };
    let exchange = || {
        selected().then_some(())?;
        let dr = SPI3.dr().as_ptr().cast::<u8>();
        let mut result = 0;
        for byte in word.to_be_bytes() {
            wait(start, 2, 2)?;
            // SAFETY: sole SPI3 owner, byte-wide access after TXE/RXNE.
            unsafe {
                dr.write_volatile(byte);
            }
            wait(start, 1, 1)?;
            // SAFETY: the received byte is ready and DR is eight bits.
            result = (result << 8) | u16::from(unsafe { dr.read_volatile() });
        }
        wait(start, 0x82, 2)?;
        delay(MHZ);
        selected().then_some(result)
    };
    let result = exchange();
    GPIOC.bsrr().write(|w| w.0 = 1 << 13);
    delay(MHZ);
    GPIOC.moder().modify(|w| w.0 &= !(3 << 24));
    result.filter(|_| idle())
}

/// Also used before entering ROM, when neither timer is clocked. Drop
/// PB12 first. Force AUX and all six bridge inputs low, selects high.
pub fn pins_off() {
    GPIOB.bsrr().write(|w| w.0 = 0xfc00_0004);
    GPIOA.bsrr().write(|w| w.0 = 0x0700_8000);
    GPIOC.bsrr().write(|w| w.0 = 1 << 13);
    GPIOB
        .moder()
        .modify(|w| w.0 = (w.0 & !0xfff0_0030) | 0x5550_0010);
    GPIOA
        .moder()
        .modify(|w| w.0 = (w.0 & !0xc03f_0000) | 0x4015_0000);
    GPIOC
        .moder()
        .modify(|w| w.0 = (w.0 & !(3 << 26)) | (1 << 26));
}

pub fn shutdown() {
    pins_off();
    TIM1.bdtr().write(|w| w.0 = 0);
    TIM1.ccer().write(|w| w.0 = 0);
    brake::stop();
    compare([0; 3]);
    cortex_m::asm::dsb();
}
pub fn compare(duty: [u16; 3]) {
    for (k, x) in duty.into_iter().enumerate() {
        TIM1.ccr(k).write(|w| w.0 = u32::from(x));
    }
}
pub fn enable_gate() {
    GPIOB.bsrr().write(|w| w.0 = 4096);
    cortex_m::asm::dsb();
}
const MOE_DEAD: u32 = 0x8000 | DEAD_TICKS as u32;
pub fn enable_pwm(start: u32, latency: u32) -> Result<u32, Fault> {
    // Stage TIM1 behind the low GPIO outputs. CCR1..3 have been zero
    // throughout idle/calibration. No phase is routed until the rendezvous.
    let a = (GPIOA.moder().read().0 & !(63 << 16)) | (42 << 16);
    let b = (GPIOB.moder().read().0 & !(63 << 26)) | (42 << 26);
    TIM1.ccer().write(|w| w.0 = 0x555);
    TIM1.bdtr().write(|w| w.0 = MOE_DEAD);
    cortex_m::asm::dsb();
    let count = xdrive_control::timing::pwm_handoff(|| {
        let count = TIM1.cnt().read().0;
        let down = TIM1.cr1().read().0 & 16 != 0;
        (
            count,
            down,
            latency + DWT::cycle_count().wrapping_sub(start),
        )
    })?;
    // Connect the common low vector, then latch neutral at the next apex.
    GPIOA.moder().write(|w| w.0 = a);
    GPIOB.moder().write(|w| w.0 = b);
    compare([TOP / 2; 3]);
    Ok(count)
}

/// TIM1 preload readback, not a measurement of the bridge outputs.
pub fn restart_snapshot(pins: u32) -> [u32; 6] {
    [
        pins,
        TIM1.ccer().read().0,
        TIM1.bdtr().read().0,
        TIM1.ccr(0).read().0,
        TIM1.ccr(1).read().0,
        TIM1.ccr(2).read().0,
    ]
}

pub fn driver_ok() -> bool {
    GPIOD.idr().read().0 & 4 != 0
}
pub fn high() -> bool {
    GPIOA.idr().read().0 & 0x700 == 0x700 && GPIOB.idr().read().0 & 0xf000 == 0
}
pub fn pins(phase: xdrive_control::bench::Phase) -> xdrive_control::telemetry::PinLevels {
    let b = GPIOB.idr().read().0;
    let a = GPIOA.idr().read().0;
    xdrive_control::telemetry::pin_levels(phase, a, b)
}
pub fn timer(pwm: bool) -> bool {
    brake::quiet()
        && TIM1.ccer().read().0 == if pwm { 0x555 } else { 0 }
        && TIM1.bdtr().read().0 == if pwm { MOE_DEAD } else { 0 }
        && TIM1.arr().read().0 == u32::from(TOP)
        && TIM1.rcr().read().0 == 1
        && TIM1.ccmr_output(0).read().0 == 0x6868
        && TIM1.ccmr_output(1).read().0 == 0x7068
        && TIM1.ccr(3).read().0 == TRIGGER
}
pub fn watchdog() {
    IWDG.kr().write(|w| w.0 = 0xcccc);
    IWDG.kr().write(|w| w.0 = 0x5555);
    IWDG.pr().write(|w| w.0 = 0);
    IWDG.rlr().write(|w| w.0 = 31); // fixed: watchdog resets the MCU about 4 ms after the last carrier
    while IWDG.sr().read().0 != 0 {}
    feed();
}
pub fn feed() {
    IWDG.kr().write(|w| w.0 = 0xaaaa);
}
