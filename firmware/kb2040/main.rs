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
use kb2040::{decode, goal_bytes, packet, parse, signed, Action, Motion, State as Servo};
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
        if !self.send(id, 2, &[33, 29]) {
            return None;
        }
        let mut frame = [0; 35];
        let deadline = Instant::now() + Duration::from_millis(3);
        while Instant::now() < deadline {
            if let Ok(byte) = self.0.read() {
                // Some adapters echo the request.
                frame.rotate_left(1);
                frame[34] = byte;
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

    async fn target(&mut self, id: u8, goal: u16, speed: u16, enable: bool) -> Option<Servo> {
        let check = |s: &Servo| {
            s.valid() && s.goal == goal && s.speed == speed && s.pos.abs_diff(goal) <= 64
        };
        let s = self
            .write(id, &goal_bytes(goal, speed))
            .await
            .filter(check)?;
        if s.torque == 1 {
            return Some(s);
        }
        if !enable {
            return None;
        }
        self.write(id, &[40, 1])
            .await
            .filter(check)
            .filter(|s| s.torque == 1)
    }

    // A stop must never re-enable torque, even after a servo reset.
    async fn hold(&mut self, id: u8) -> Option<Servo> {
        let s = self.state(id)?;
        if s.torque == 0 {
            return Some(s);
        }
        if !s.valid() {
            return None;
        }
        self.write(id, &goal_bytes(s.pos, 100))
            .await
            .filter(|r| r.valid() && r.goal == s.pos)
    }

    async fn command(
        &mut self,
        id: u8,
        action: Action,
        active: &mut Option<Motion>,
    ) -> Option<Servo> {
        if let Some(m) = active.as_ref() {
            if id != m.id
                || !matches!(
                    action,
                    Action::Drive(_) | Action::Renew(_) | Action::Off | Action::Hold
                )
            {
                let old = active.take()?;
                self.hold(old.id).await?;
            }
        }
        match action {
            Action::Bench | Action::Watch => self.state(id),
            Action::Off => {
                *active = None;
                self.write(id, &[40, 0]).await.filter(|s| s.torque == 0)
            }
            Action::Hold => {
                if active.take().is_some() {
                    self.hold(id).await
                } else {
                    self.state(id)
                }
            }
            Action::Jog(delta) => {
                let goal = self.state(id)?.jog(delta)?;
                self.target(id, goal, 100, true).await
            }
            Action::Drive(speed) | Action::Renew(speed) => {
                let start = matches!(action, Action::Drive(_));
                if !start && active.is_none() {
                    return None;
                }
                let s = self.state(id)?;
                let goal = s.drive(speed)?;
                let now = Instant::now().as_millis();
                if let Some(m) = active.as_mut() {
                    if s.torque != 1 || m.expired(now) || m.stalled(now, s.pos) {
                        return None;
                    }
                }
                if active
                    .as_ref()
                    .is_none_or(|m| m.direction != speed.signum())
                {
                    *active = Some(Motion {
                        id,
                        renewed: now,
                        anchor: s.pos,
                        moved: now,
                        direction: speed.signum(),
                    });
                }
                active.as_mut()?.renewed = now;
                if s.goal == goal && s.speed == speed.unsigned_abs() && s.torque == 1 {
                    Some(s)
                } else {
                    self.target(id, goal, speed.unsigned_abs(), start).await
                }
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
            let mut extended = false;
            let mut overflow = false;
            let mut active: Option<Motion> = None;
            loop {
                if active
                    .as_ref()
                    .is_some_and(|m| !cdc.dtr() || m.expired(Instant::now().as_millis()))
                {
                    if let Some(m) = active.take() {
                        bus.hold(m.id).await;
                    }
                }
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
                            if let Some((target, action)) = parse(&line).filter(|(_, a)| {
                                !overflow
                                    && (!matches!(a, Action::Drive(_) | Action::Renew(_))
                                        || cdc.dtr())
                            }) {
                                id = target;
                                match action {
                                    Action::Bench => extended = true,
                                    Action::Watch => extended = false,
                                    _ => {}
                                }
                                if let Some(s) = bus.command(id, action, &mut active).await {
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
                                if let Some(m) = active.take() {
                                    bus.hold(m.id).await;
                                }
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
                    if extended {
                        let _ = writeln!(out, "{} {} {} {}", s.pos, s.error, s.load, s.torque);
                    } else {
                        let _ = writeln!(out, "{} {}", s.pos, s.error);
                    }
                } else {
                    let _ = out.push_str(if extended { "- - - -\n" } else { "- -\n" });
                }
                if matches!(
                    with_timeout(Duration::from_millis(10), cdc.write_packet(out.as_bytes())).await,
                    Ok(Err(_))
                ) {
                    break;
                }
            }
            if let Some(m) = active.take() {
                bus.hold(m.id).await;
            }
        }
    };
    join(usb.run(), run).await;
}
