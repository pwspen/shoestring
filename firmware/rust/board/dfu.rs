//! Reset into STM32F405 system memory (AN2606). No flash writes in the application.
use core::mem::MaybeUninit;
use cortex_m::{asm, peripheral::SCB};
use embassy_stm32::pac::{ADC1, ADC2, GPIOA, GPIOB, GPIOC, RCC, SPI3, SYSCFG, TIM1, USB_OTG_FS};
use xdrive_control::dfu::{ROM, TICKET, valid_boot, valid_vectors};

// cortex-m-rt leaves this NOLOAD section alone across SYSRESETREQ.
#[unsafe(link_section = ".uninit.dfu")]
static mut REQUEST: MaybeUninit<[u32; 2]> = MaybeUninit::uninit();

fn pins_low() -> bool {
    GPIOB.idr().read().0 & 0xf000 == 0 && GPIOA.idr().read().0 & 0x700 == 0
}

/// Called once before clock setup, USB or enabling application interrupts.
pub fn resume(scb: &mut SCB) {
    let flags = RCC.csr().read().0;
    let words = (&raw mut REQUEST).cast::<u32>();
    let (first, second);
    // SAFETY: read potentially indeterminate SRAM as hardware bits, before
    // any other user. Consume both words even on an invalid/cold reset.
    unsafe {
        core::arch::asm!(
            "ldr {a}, [{p}]",
            "ldr {b}, [{p}, #4]",
            p = in(reg) words,
            a = out(reg) first,
            b = out(reg) second,
            options(nostack, preserves_flags)
        );
        words.write_volatile(0);
        words.add(1).write_volatile(0);
    }
    asm::dsb();
    if !valid_boot(flags, [first, second]) {
        return;
    }
    RCC.ahb1enr().modify(|w| {
        w.set_gpioaen(true);
        w.set_gpioben(true);
        w.set_gpiocen(true);
    });
    RCC.apb2enr().modify(|w| w.set_syscfgen(true));
    asm::dsb();
    // Low gate and bridge, high chip selects. Leave PA11/12 for ROM USB.
    GPIOB.bsrr().write(|w| w.0 = 0xf000_0004);
    GPIOA.bsrr().write(|w| w.0 = 0x0700_8000);
    GPIOC.bsrr().write(|w| w.0 = 1 << 13);
    GPIOB
        .moder()
        .modify(|w| w.0 = (w.0 & !0xff00_0030) | 0x5500_0010);
    GPIOA
        .moder()
        .modify(|w| w.0 = (w.0 & !0xc03f_0000) | 0x4015_0000);
    GPIOC
        .moder()
        .modify(|w| w.0 = (w.0 & !(3 << 26)) | (1 << 26));
    asm::dsb();
    let vectors = ROM as *const u32;
    // SAFETY: AN2606 identifies this read-only vector table on the F405.
    let (stack, entry) = unsafe { (vectors.read_volatile(), vectors.add(1).read_volatile()) };
    if !pins_low() || !valid_vectors(stack, entry) {
        return;
    }
    // Give the host a clear disconnect before ROM attaches. After
    // SYSRESETREQ the F405 runs on 16 MHz HSI, the USB pins are inputs
    // and the software-started IWDG is stopped. Only a valid ticket
    // reaches this delay. Check the bridge again before handing over.
    asm::delay(16_000 * 50);
    if !pins_low() {
        return;
    }
    SYSCFG.memrm().write(|w| w.set_mem_mode(1));
    // SAFETY: the validated F405 ROM vector base is aligned and mapped.
    unsafe { scb.vtor.write(ROM) };
    asm::dsb();
    asm::isb();
    // SAFETY: reset clock tree, validated ROM vectors, no active application IRQs.
    unsafe { asm::bootload(vectors) }
}

/// No USB acknowledgment is needed. The host waits for the paired ROM identity.
pub fn reset() {
    cortex_m::interrupt::free(|_| {
        if !crate::profile::off() {
            return;
        }
        TIM1.cr1().modify(|w| w.0 &= !1);
        ADC1.cr1().write(|w| w.0 = 0);
        ADC1.cr2().write(|w| w.0 = 0);
        ADC2.cr2().write(|w| w.0 = 0);
        SPI3.cr1().write(|w| w.0 = 0);
        GPIOB.bsrr().write(|w| w.0 = 0xf000_0004);
        if !crate::profile::off() {
            return;
        }
        // The ADC can no longer feed IWDG. Reset immediately and do the
        // USB detach wait on the other side of the reset.
        USB_OTG_FS.dctl().modify(|w| w.set_sdis(true));
        asm::dsb();
        if !crate::profile::off() {
            SCB::sys_reset()
        }
        RCC.csr().modify(|w| w.set_rmvf(true));
        // SAFETY: sole writer after startup with interrupts masked. Both
        // words must reach SRAM before reset, or normal startup wins.
        unsafe { (&raw mut REQUEST).write_volatile(MaybeUninit::new(TICKET)) };
        asm::dsb();
        SCB::sys_reset();
    })
}
