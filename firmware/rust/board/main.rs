#![no_std]
#![no_main]

mod dfu;
mod hardware;
mod profile;

use core::fmt::Write;
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_stm32::{
    bind_interrupts,
    gpio::{Level, Output, Speed},
    interrupt::{self, InterruptExt, Priority},
    pac::TIM5,
    peripherals, usb,
};
use embassy_usb::{
    Builder, Config,
    class::cdc_acm::{CdcAcmClass, State},
};
use xdrive_control::dfu::{Action, Session, serial};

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
    dfu::resume(&mut core.SCB);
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
    let id = serial(embassy_stm32::uid::uid());
    let mut cfg = Config::new(0x0483, 0x5740);
    cfg.serial_number = Some(core::str::from_utf8(&id).unwrap());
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
            let mut session = Session::default();
            while let Ok(n) = cdc.read_packet(&mut bytes).await {
                for &byte in &bytes[..n] {
                    if byte != b'\n' {
                        invalid |= line.push(byte).is_err();
                        continue;
                    }
                    let mut reply = heapless::String::<512>::new();
                    let command = if invalid { &[][..] } else { line.as_slice() };
                    // CC1IF stays high after the two-second expiry, even if
                    // the 32-bit counter wraps during a long USB silence.
                    if TIM5.sr().read().0 & 2 != 0 {
                        session = Session::default();
                    }
                    let now = TIM5.cnt().read();
                    match session.command(command, now, cdc.dtr() && hardware::disabled()) {
                        Action::Profile => profile::report(&mut reply),
                        Action::Ready(token) => {
                            TIM5.ccr(0)
                                .write_value(now.wrapping_add(xdrive_control::dfu::EXPIRY));
                            TIM5.sr().write(|w| w.0 = 0);
                            writeln!(
                                reply,
                                "XDRIVE RUST1 GATE_OFF {}",
                                core::str::from_utf8(&token).unwrap()
                            )
                            .unwrap();
                        }
                        Action::Reset => {
                            dfu::reset();
                            writeln!(reply, "ERR gate").unwrap();
                        }
                        Action::Reject => writeln!(reply, "ERR disabled").unwrap(),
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
