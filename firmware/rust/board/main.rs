#![no_std]
#![no_main]

mod hardware;
mod profile;

use core::fmt::Write;
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_stm32::{
    bind_interrupts,
    gpio::{Level, Output, Speed},
    interrupt::{self, InterruptExt, Priority},
    peripherals, usb,
};
use embassy_usb::{
    Builder, Config,
    class::cdc_acm::{CdcAcmClass, State},
};

bind_interrupts!(struct Irqs{OTG_FS=>usb::InterruptHandler<peripherals::USB_OTG_FS>;});

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    cortex_m::interrupt::disable();
    loop {
        cortex_m::asm::wfi()
    }
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut core = cortex_m::Peripherals::take().unwrap();
    core.DCB.enable_trace();
    core.DWT.enable_cycle_counter();
    let p = embassy_stm32::init(hardware::clocks());
    // These outputs live for the lifetime of the executor. No PWM pin mux.
    let _off = [
        Output::new(p.PB12, Level::Low, Speed::Low),
        Output::new(p.PA8, Level::Low, Speed::Low),
        Output::new(p.PA9, Level::Low, Speed::Low),
        Output::new(p.PA10, Level::Low, Speed::Low),
        Output::new(p.PB13, Level::Low, Speed::Low),
        Output::new(p.PB14, Level::Low, Speed::Low),
        Output::new(p.PB15, Level::Low, Speed::Low),
    ];
    let _selects = [
        Output::new(p.PA15, Level::High, Speed::High),
        Output::new(p.PC13, Level::High, Speed::High),
        Output::new(p.PB2, Level::High, Speed::High),
    ];
    interrupt::OTG_FS.set_priority(Priority::P6);
    let mut ep = [0; 256];
    let driver = usb::Driver::new_fs(
        p.USB_OTG_FS,
        Irqs,
        p.PA12,
        p.PA11,
        &mut ep,
        Default::default(),
    );
    let mut cfg = Config::new(0xc0de, 0xcafe);
    cfg.product = Some("XDrive disabled rehearsal");
    cfg.max_power = 100;
    let mut desc = [0; 256];
    let mut bos = [0; 64];
    let mut control = [0; 64];
    let mut state = State::new();
    let mut builder = Builder::new(driver, cfg, &mut desc, &mut bos, &mut [], &mut control);
    let mut cdc = CdcAcmClass::new(&mut builder, &mut state, 64);
    let mut usb = builder.build();
    profile::start();
    join(usb.run(), async {
        let mut bytes = [0; 64];
        let mut line = heapless::Vec::<u8, 32>::new();
        'connect: loop {
            cdc.wait_connection().await;
            line.clear();
            let mut invalid = false;
            while let Ok(n) = cdc.read_packet(&mut bytes).await {
                for &byte in &bytes[..n] {
                    if byte != b'\n' {
                        invalid |= line.push(byte).is_err();
                        continue;
                    }
                    let mut reply = heapless::String::<512>::new();
                    if !invalid && matches!(line.as_slice(), b"PROFILE" | b"PROFILE\r") {
                        profile::report(&mut reply);
                    } else {
                        writeln!(reply, "ERR disabled, PROFILE only").unwrap();
                    }
                    line.clear();
                    invalid = false;
                    for chunk in reply.as_bytes().chunks(64) {
                        if cdc.write_packet(chunk).await.is_err() {
                            continue 'connect;
                        }
                    }
                    if reply.len().is_multiple_of(64) && cdc.write_packet(&[]).await.is_err() {
                        continue 'connect;
                    }
                }
            }
        }
    })
    .await;
}
