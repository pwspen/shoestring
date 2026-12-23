#![no_std]
#![no_main]

use core::fmt::Write;
use embassy_executor::Spawner;
use embassy_futures::{
    join::join,
    select::{select, Either},
};
use embassy_rp::{
    bind_interrupts,
    gpio::{Input, Level, Output, Pull},
    peripherals::{UART0, USB},
    uart::{self, Blocking, Uart},
    usb,
};
use embassy_time::{with_timeout, Duration, Instant, Timer};
use embassy_usb::{
    class::cdc_acm::{CdcAcmClass, State},
    Builder, Config,
};
use embedded_hal_nb::serial::Read;
use heapless::{String, Vec};
use kb2040::{decode, packet, parse, signed, Action};
use panic_halt as _;

bind_interrupts!(struct Irqs {
    USBCTRL_IRQ => usb::InterruptHandler<USB>;
});

struct Bus(Uart<'static, UART0, Blocking>);

impl Bus {
    fn send(&mut self, id: u8, op: u8, args: &[u8]) -> bool {
        // Discard stale replies before each request, even with a noisy bus.
        for _ in 0..64 {
            if matches!(self.0.read(), Err(nb::Error::WouldBlock)) {
                break;
            }
        }
        self.0
            .blocking_write(packet(&mut [0; 16], id, op, args))
            .is_ok()
            && self.0.blocking_flush().is_ok()
    }

    fn state(&mut self, id: u8) -> Option<kb2040::State> {
        if !self.send(id, 2, &[33, 25]) {
            return None;
        }
        let mut frame = [0; 31];
        let deadline = Instant::now() + Duration::from_millis(3);
        while Instant::now() < deadline {
            if let Ok(byte) = self.0.read() {
                // Some adapters echo the request.
                frame.rotate_left(1);
                frame[30] = byte;
                if let Some(s) = decode(id, &frame) {
                    return Some(s);
                }
            }
        }
        None
    }

    async fn write(&mut self, id: u8, args: &[u8]) -> Option<kb2040::State> {
        if !self.send(id, 3, args) {
            return None;
        }
        Timer::after_millis(2).await;
        self.state(id)
    }

    async fn command(&mut self, id: u8, action: Action) -> Option<kb2040::State> {
        match action {
            Action::Watch => self.state(id),
            Action::Off => self.write(id, &[40, 0]).await.filter(|s| s.torque == 0),
            Action::Jog(delta) => {
                let args = self.state(id)?.jog(delta)?;
                let goal = u16::from_le_bytes([args[2], args[3]]);
                let check = |s: &kb2040::State| {
                    s.error == 0
                        && s.mode == 0
                        && s.goal == goal
                        && s.speed == 100
                        && s.pos.abs_diff(goal) <= 64
                };
                let s = self.write(id, &args).await.filter(check)?;
                if s.torque == 1 {
                    return Some(s);
                }
                self.write(id, &[40, 1])
                    .await
                    .filter(check)
                    .filter(|s| s.torque == 1)
            }
        }
    }
}

fn sample(data: &Input<'_>, clock: &mut Output<'_>) -> Option<i32> {
    let mut bits = 0;
    // Hold each high pulse well below the HX711 power-down threshold.
    cortex_m::interrupt::free(|_| {
        for i in 0..25 {
            clock.set_high();
            cortex_m::asm::delay(125);
            if i < 24 {
                bits = (bits << 1) | u32::from(data.is_high())
            }
            clock.set_low();
            cortex_m::asm::delay(125);
        }
    });
    // After the gain-select pulse (A, x128), DOUT must return high.
    data.is_high().then(|| signed(bits))
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_rp::init(Default::default());
    let data = Input::new(p.PIN_4, Pull::Up);
    let mut clock = Output::new(p.PIN_5, Level::Low);
    let mut cfg = uart::Config::default();
    cfg.baudrate = 1_000_000;
    let mut bus = Bus(Uart::new_blocking(p.UART0, p.PIN_0, p.PIN_1, cfg));
    let mut config = Config::new(0xc0de, 0xca11);
    config.product = Some("KB2040 Force");
    config.serial_number = Some("KB2040FORCE");
    let driver = usb::Driver::new(p.USB, Irqs);
    let mut descriptors = [0; 256];
    let mut bos = [0; 256];
    let mut ctrl = [0; 64];
    let mut state = State::new();
    let mut builder = Builder::new(
        driver,
        config,
        &mut descriptors,
        &mut bos,
        &mut [],
        &mut ctrl,
    );
    let mut cdc = CdcAcmClass::new(&mut builder, &mut state, 64);
    let mut usb = builder.build();
    let run = async {
        let mut id = 1;
        let mut buf = [0; 64];
        let mut line = Vec::<u8, 48>::new();
        let mut last = Instant::now();
        loop {
            cdc.wait_connection().await;
            line.clear();
            let mut overflow = false;
            loop {
                let mut out = String::<64>::new();
                match select(cdc.read_packet(&mut buf), Timer::after_micros(250)).await {
                    Either::First(Err(_)) => break,
                    Either::First(Ok(n)) => {
                        for &byte in &buf[..n] {
                            if byte != b'\n' {
                                overflow |= line.push(byte).is_err();
                                continue;
                            }
                            out.clear();
                            if let Some((target, action)) = parse(&line).filter(|_| !overflow) {
                                id = target;
                                if let Some(s) = bus.command(id, action).await {
                                    let _ = writeln!(
                                        out,
                                        "OK {id} {} {} {} {}",
                                        s.pos, s.mode, s.torque, s.error
                                    );
                                }
                            }
                            line.clear();
                            overflow = false;
                            if out.is_empty() {
                                let _ = out.push_str("ERR\n");
                            }
                            let _ = with_timeout(
                                Duration::from_millis(20),
                                cdc.write_packet(out.as_bytes()),
                            )
                            .await;
                        }
                        continue;
                    }
                    Either::Second(_) => {}
                }
                let now = Instant::now();
                let raw = if data.is_low() {
                    sample(&data, &mut clock)
                } else {
                    None
                };
                if raw.is_none() && last.elapsed() < Duration::from_millis(500) {
                    continue;
                }
                last = now;
                let _ = write!(out, "S {} ", now.as_micros());
                if let Some(value) = raw {
                    let _ = write!(out, "{value} ");
                } else {
                    let _ = out.push_str("- ");
                }
                let _ = write!(out, "{id} ");
                if let Some(s) = bus.state(id) {
                    let _ = writeln!(out, "{} {}", s.pos, s.error);
                } else {
                    let _ = out.push_str("- -\n");
                }
                if matches!(
                    with_timeout(Duration::from_millis(10), cdc.write_packet(out.as_bytes())).await,
                    Ok(Err(_))
                ) {
                    break;
                }
            }
        }
    };
    join(usb.run(), run).await;
}
