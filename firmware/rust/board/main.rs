#![no_std]
#![no_main]

mod brake;
mod dfu;
mod hardware;
mod profile;
mod slot;

use core::fmt::Write;
use embassy_executor::Spawner;
use embassy_futures::join::join3;
use embassy_stm32::{
    bind_interrupts,
    gpio::{Level, Output, Speed},
    interrupt::{self, InterruptExt, Priority},
    pac::TIM5,
    peripherals, usb,
};
use embassy_usb::{
    Builder, Config,
    class::cdc_acm::{CdcAcmClass, Sender, State},
    driver::EndpointError,
};
use xdrive_control::dfu::{Action, Session, serial};

type Usb<'d> = usb::Driver<'d, peripherals::USB_OTG_FS>;

bind_interrupts!(struct Irqs{OTG_FS=>usb::InterruptHandler<peripherals::USB_OTG_FS>;});

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    cortex_m::interrupt::disable();
    hardware::shutdown();
    loop {
        cortex_m::asm::wfi()
    }
}

/// One reply in full packets and a shorter last one, which ends it.
async fn send<'d>(
    tx: &mut Sender<'d, Usb<'d>>,
    bytes: impl IntoIterator<Item = u8>,
) -> Result<(), EndpointError> {
    let mut packet = heapless::Vec::<u8, 64>::new();
    for byte in bytes {
        if packet.is_full() {
            tx.write_packet(&packet).await?;
            packet.clear();
        }
        let _ = packet.push(byte);
    }
    let full = packet.is_full();
    tx.write_packet(&packet).await?;
    if full {
        tx.write_packet(&[]).await?;
    }
    Ok(())
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut core = cortex_m::Peripherals::take().unwrap();
    dfu::resume(&mut core.SCB);
    let watchdog_reset = embassy_stm32::pac::RCC.csr().read().0 & (1 << 29) != 0;
    embassy_stm32::pac::RCC.csr().modify(|w| w.set_rmvf(true));
    core.DCB.enable_trace();
    core.DWT.enable_cycle_counter();
    let p = embassy_stm32::init(hardware::clocks());
    // These outputs live for the lifetime of the executor. Only ADC changes the mux.
    let _off = [
        Output::new(p.PB12, Level::Low, Speed::Low),
        Output::new(p.PB10, Level::Low, Speed::Low),
        Output::new(p.PB11, Level::Low, Speed::Low),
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
    cfg.product = Some("XDrive Rust bench");
    cfg.max_power = 100;
    let mut desc = [0; 256];
    let mut bos = [0; 64];
    let mut control = [0; 64];
    let mut state = State::new();
    let mut builder = Builder::new(driver, cfg, &mut desc, &mut bos, &mut [], &mut control);
    let cdc = CdcAcmClass::new(&mut builder, &mut state, 64);
    let mut usb = builder.build();
    let (mut tx, mut rx, lines) = cdc.split_with_control();
    profile::start(watchdog_reset);
    join3(
        usb.run(),
        async {
            loop {
                lines.control_changed().await;
                profile::connected(lines.dtr());
            }
        },
        async {
            let mut bytes = [0; 64];
            let mut line = heapless::Vec::<u8, 512>::new();
            'connect: loop {
                rx.wait_connection().await;
                line.clear();
                let mut invalid = false;
                let mut session = Session::default();
                let mut epoch = profile::epoch();
                let mut upload = xdrive_control::trajectory::Upload::default();
                while let Ok(n) = rx.read_packet(&mut bytes).await {
                    if profile::epoch() != epoch {
                        // Never splice a USB command or DFU token across clients.
                        line.clear();
                        invalid = false;
                        epoch = profile::epoch();
                        upload = Default::default();
                        session = Session::default();
                    }
                    if !rx.dtr() {
                        continue;
                    }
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
                        match session.command(command, now, rx.dtr() && profile::off()) {
                            Action::Profile => profile::report(&mut reply),
                            Action::Ready(token) => {
                                TIM5.ccr(0)
                                    .write_value(now.wrapping_add(xdrive_control::dfu::EXPIRY));
                                TIM5.sr().write(|w| w.0 = 0);
                                reply.write_str("XDRIVE RUST1 GATE_OFF ").unwrap();
                                reply
                                    .write_str(core::str::from_utf8(&token).unwrap())
                                    .unwrap();
                                reply.write_char('\n').unwrap();
                            }
                            Action::Reset => {
                                dfu::reset();
                                writeln!(reply, "ERR gate").unwrap();
                            }
                            Action::Reject => {
                                let bytes = command.strip_suffix(b"\r").unwrap_or(command);
                                if bytes == b"READ" && rx.dtr() {
                                    profile::read(&mut reply);
                                } else if bytes == b"LOG" {
                                    // Records that arrive meanwhile wait for the next one.
                                    let count = profile::RECORDS.len();
                                    let words =
                                        (0..count).filter_map(|_| profile::RECORDS.pop()).flatten();
                                    let bytes = words.flat_map(u32::to_le_bytes);
                                    if send(&mut tx, [count as u8].into_iter().chain(bytes))
                                        .await
                                        .is_err()
                                    {
                                        continue 'connect;
                                    }
                                } else if bytes == b"!" && profile::off() {
                                    writeln!(reply, "ERR disabled").unwrap();
                                } else {
                                    profile::command(bytes, &mut upload);
                                }
                            }
                        }
                        line.clear();
                        invalid = false;
                        if reply.is_empty() {
                            continue;
                        }
                        if send(&mut tx, reply.bytes()).await.is_err() {
                            continue 'connect;
                        }
                    }
                }
                profile::connected(false);
            }
        },
    )
    .await;
}
