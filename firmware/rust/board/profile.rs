//! ADC owns the bridge. TIM2 consumes complete feedback windows. USB
//! requests snapshots without masking either control interrupt.
use crate::{brake, hardware, slot::Slot};
use core::{
    fmt::Write,
    sync::atomic::{
        AtomicBool, AtomicU32,
        Ordering::{Acquire, Relaxed, Release},
    },
};
use cortex_m::peripheral::DWT;
use embassy_stm32::{
    interrupt::{self, InterruptExt, Priority},
    pac::{ADC1, ADC2, TIM1, TIM5},
};
use xdrive_control::{
    Fault,
    bench::{Bench, Phase, Report},
    command::{Command, parse},
    current::Sample,
    encoder::Startup,
    limits,
    model::Motor,
    motion::{Config, Feedback, Motion, Target},
    record::{Carrier, Ring},
    telemetry::{Snapshot, decimal},
    timing,
};

static COMMAND: Slot<Command> = Slot::new();
static STOP: AtomicBool = AtomicBool::new(false);
static LOST: AtomicBool = AtomicBool::new(false);
static INVALID: AtomicBool = AtomicBool::new(false);
static EPOCH: AtomicU32 = AtomicU32::new(0);
static DTR: AtomicBool = AtomicBool::new(false);
static OFF: AtomicBool = AtomicBool::new(true);
static TICKS: AtomicU32 = AtomicU32::new(0);
static PWM_START: AtomicU32 = AtomicU32::new(0);
static APERTURE: AtomicU32 = AtomicU32::new(0);
static FAULT: AtomicU32 = AtomicU32::new(0);
static REQUESTED: AtomicBool = AtomicBool::new(false);
static SNAPSHOT: Slot<Snapshot> = Slot::new();
type Window = (Feedback, Option<Target>, Option<i32>, Option<Carrier>);
// A run's settings are only written on the first window, before pending TIM2.
static SETUP: Slot<Config> = Slot::new();
static WINDOW: Slot<Window> = Slot::new();
/// TIM2 writes the drive's records and only the USB foreground takes them.
pub static RECORDS: Ring = Ring::new();
static BUSY: AtomicBool = AtomicBool::new(false);
static REQUEST: AtomicU32 = AtomicU32::new(0);
static DISTURBANCE: AtomicU32 = AtomicU32::new(0);
static RAMP: AtomicU32 = AtomicU32::new(0);
static FLAGS: AtomicU32 = AtomicU32::new(0);
static MOTION_MAX: AtomicU32 = AtomicU32::new(0);
static MOTION_TICKS: AtomicU32 = AtomicU32::new(0);
static FOC_TICKS: AtomicU32 = AtomicU32::new(0);
static BRAKE_PULSES: AtomicU32 = AtomicU32::new(0);
static SENSE_MAX: AtomicU32 = AtomicU32::new(0);
static CONTROL_MAX: AtomicU32 = AtomicU32::new(0);
static COMPUTE: AtomicU32 = AtomicU32::new(0);
static WORST: AtomicU32 = AtomicU32::new(0);
static LAST_WORD: AtomicU32 = AtomicU32::new(u32::MAX);
static BAD_TICK: AtomicU32 = AtomicU32::new(0);
static STARTED: AtomicBool = AtomicBool::new(false);

pub fn epoch() -> u32 {
    EPOCH.load(Acquire)
}
pub fn connected(dtr: bool) {
    DTR.store(dtr, Release);
    if !dtr {
        EPOCH.fetch_add(1, Release);
        LOST.store(true, Release);
    }
}
pub fn off() -> bool {
    OFF.load(Acquire) && COMMAND.empty() && hardware::disabled()
}

// Keep the command parser out of the USB future's poll routine.
#[inline(never)]
pub fn command(bytes: &[u8], upload: &mut xdrive_control::trajectory::Upload) {
    let idle = off() && !BUSY.load(Acquire) && FAULT.load(Relaxed) == 0;
    if let Some(chunk) = bytes.strip_prefix(b"DATA ")
        && idle
    {
        upload.append(chunk);
        return;
    }
    let cmd = if let Some(line) = bytes.strip_prefix(b"PATH ")
        && idle
    {
        upload.command(line).unwrap_or(Command::Invalid)
    } else {
        parse(bytes)
    };
    if matches!(cmd, Command::Stop) {
        STOP.store(true, Release);
    } else if !COMMAND.send(cmd) {
        INVALID.store(true, Release);
    }
}
fn latch(f: Fault) {
    let _ = FAULT.compare_exchange(0, f as u32 + 1, Relaxed, Relaxed);
}
pub fn report(reply: &mut impl Write) {
    reply.write_str("RUST off=").unwrap();
    decimal(reply, u32::from(off())).unwrap();
    for (name, value) in [
        (" ticks=", &TICKS),
        (" fault=", &FAULT),
        (" compute_max=", &COMPUTE),
        (" total_max=", &WORST),
        (" sense_max=", &SENSE_MAX),
        (" control_max=", &CONTROL_MAX),
        (" motion_max=", &MOTION_MAX),
        (" foc_ticks=", &FOC_TICKS),
        (" brake_pulses=", &BRAKE_PULSES),
        (" motion_ticks=", &MOTION_TICKS),
        (" fault_tick=", &BAD_TICK),
        (" aperture=", &APERTURE),
        (" pwm_start=", &PWM_START),
        (" encoder_word=", &LAST_WORD),
    ] {
        reply.write_str(name).unwrap();
        decimal(reply, value.load(Relaxed)).unwrap();
    }
    // The dashboard refuses runs unless this matches its limits.toml and
    // protocol.toml.
    reply.write_str(" config=").unwrap();
    decimal(reply, xdrive_control::limits::CRC).unwrap();
    reply.write_char('\n').unwrap();
}

#[inline(always)]
fn snapshot(sample: &Report) -> Snapshot {
    Snapshot {
        sample: *sample,
        worst: WORST.load(Relaxed).max(COMPUTE.load(Relaxed)),
        disturbance: DISTURBANCE.load(Relaxed) as i32,
        ramp: RAMP.load(Relaxed) as i32,
        flags: FLAGS.load(Relaxed),
        off: hardware::disabled(),
        fault: FAULT.load(Relaxed),
        aperture: APERTURE.load(Relaxed),
    }
}

#[inline(never)]
fn publish(sample: &Report) {
    SNAPSHOT.send_with(|| snapshot(sample));
}

pub fn read(reply: &mut impl Write) {
    let frame = if STARTED.load(Acquire) {
        REQUESTED.store(true, Release);
        loop {
            if let Some(frame) = SNAPSHOT.take() {
                break frame;
            }
            core::hint::spin_loop();
        }
    } else {
        snapshot(&Report {
            phase: Phase::Halt,
            ..Report::default()
        })
    };
    frame.write(reply).unwrap();
}

pub fn start(watchdog_reset: bool) {
    if let Err(f) = hardware::init() {
        latch(f);
        return;
    }
    if watchdog_reset {
        latch(Fault::Watchdog);
    }
    interrupt::ADC.set_priority(Priority::P0);
    interrupt::TIM2.set_priority(Priority::P2);
    interrupt::ADC.unpend();
    interrupt::TIM2.unpend();
    hardware::watchdog();
    // SAFETY: both handlers and their private state are installed. TIM2's
    // brake output has all timer IRQ sources disabled. Only software pends it.
    unsafe {
        interrupt::ADC.enable();
        interrupt::TIM2.enable();
    }
    TIM1.cr1().modify(|w| w.0 |= 1);
    STARTED.store(true, Release);
}

#[cortex_m_rt::interrupt]
fn TIM2() {
    static mut CONTROL: Option<Motion> = None;
    let start = DWT::cycle_count();
    let Some((input, target, reference, carrier)) = WINDOW.take() else {
        return;
    };
    let result = (|| {
        if let Some(c) = SETUP.take() {
            *CONTROL = Some(Motion::new(Motor::BENCH, c)?);
        }
        let control = CONTROL.as_mut().ok_or(Fault::Config)?;
        if let Some(v) = reference {
            control.reference(v)?;
        }
        if let Some(t) = target {
            control.set_target(t)?;
        }
        let q = control.step(input)?;
        DISTURBANCE.store((control.disturbance() * 1000.) as i32 as u32, Relaxed);
        RAMP.store(
            (control.ramp() * (60000. / core::f32::consts::TAU)) as i32 as u32,
            Relaxed,
        );
        FLAGS.store(u32::from(control.constraints()), Relaxed);
        REQUEST.store(q.to_bits(), Release);
        if let Some(carrier) = carrier {
            RECORDS.push(carrier.finish(&input, control, q));
        }
        MOTION_TICKS.fetch_add(1, Relaxed);
        Ok(())
    })();
    if let Err(f) = result {
        latch(f);
    }
    MOTION_MAX.fetch_max(DWT::cycle_count().wrapping_sub(start), Relaxed);
    BUSY.store(false, Release);
}

fn check_compute(start: u32, delay: u32) -> Result<(), Fault> {
    let compute = delay + DWT::cycle_count().wrapping_sub(start);
    COMPUTE.fetch_max(compute, Relaxed);
    timing::budget(compute, 0)
}

fn cycle(
    bench: &mut Bench,
    startup: &mut Startup,
    tick: u32,
    mut sample: Sample,
    mut cmd: Option<&Command>,
    start: u32,
    delay: u32,
) -> Result<(), Fault> {
    let before = bench.report.phase;
    let lost = LOST.swap(false, Acquire);
    if INVALID.swap(false, Acquire) {
        cmd = Some(&Command::Invalid);
    }
    if STOP.swap(false, Acquire) {
        cmd = Some(&Command::Stop);
    }
    if lost || !DTR.load(Acquire) {
        if before != Phase::Idle {
            return Err(Fault::Usb);
        }
        cmd = None;
    }
    if bench.check_driver() && !hardware::driver_ok() {
        return Err(Fault::Driver);
    }
    // Save the real conversion even if SPI or the first frame fails.
    bench.report.bus = sample.bus;
    if bench.brake(sample.bus) {
        brake::pulse(start, delay)?;
        BRAKE_PULSES.fetch_add(1, Relaxed);
    }
    if !bench.needs_angle() {
        sample.rotor = bench.report.rotor;
    } else if let Some(word) = bench.driver_command() {
        bench.driver_reply(hardware::driver(word).ok_or(Fault::Gain)?)?;
        sample.rotor = bench.report.rotor;
    } else {
        let word = hardware::rotor_word()?;
        LAST_WORD.store(word, Relaxed);
        let Some(angle) = startup.sample(word)? else {
            // No command reaches Bench until acquisition completes.
            if before != Phase::Idle || !hardware::disabled() {
                return Err(Fault::Gate);
            }
            if !limits::within(sample.bus, limits::bus::RUNNING_ADC) {
                return Err(Fault::Bus);
            }
            bench.report.tick = tick;
            return check_compute(start, delay);
        };
        sample.rotor = angle;
    }
    let update = bench.step(tick, sample, cmd, f32::from_bits(REQUEST.load(Acquire)))?;
    let after = bench.report.phase;
    if before != after {
        if matches!(after, Phase::Idle | Phase::Pause) {
            hardware::shutdown();
            if !hardware::disabled() {
                return Err(Fault::Gate);
            }
            OFF.store(after == Phase::Idle, Release);
        } else if before == Phase::Idle {
            if BUSY.load(Acquire) || !hardware::disabled() {
                return Err(Fault::Gate);
            }
            OFF.store(false, Release);
            REQUEST.store(0, Release);
            DISTURBANCE.store(0, Relaxed);
            RAMP.store(0, Relaxed);
            FLAGS.store(0, Relaxed);
            PWM_START.store(0, Relaxed);
            BRAKE_PULSES.store(0, Relaxed);
            WORST.store(0, Relaxed);
            SENSE_MAX.store(0, Relaxed);
            CONTROL_MAX.store(0, Relaxed);
            COMPUTE.store(0, Relaxed);
        }
    }
    if after == Phase::Test && !bench.saw_high && hardware::high() {
        bench.saw_high = true;
    }
    check_compute(start, delay)?;
    if let Some(update) = update {
        if let Some(duty) = update.duty {
            hardware::compare(duty);
            FOC_TICKS.fetch_add(1, Relaxed);
        }
        if let Some(window) = update.window {
            if BUSY.swap(true, Acquire) {
                return Err(Fault::Stale);
            }
            if let Some(cfg) = bench.take_motion_config()
                && !SETUP.send_with(|| *cfg)
            {
                return Err(Fault::Stale);
            }
            let frame = (
                window,
                bench.take_target(),
                bench.report.reference,
                (after == Phase::Drive).then(|| Carrier::new(&bench.report)),
            );
            if !WINDOW.send(frame) {
                return Err(Fault::Stale);
            }
            interrupt::TIM2.pend();
        }
    } else if before != after {
        match after {
            Phase::Offsets => hardware::enable_gate(),
            Phase::Drive | Phase::Test | Phase::Restart => {
                brake::prepare(after == Phase::Drive)?;
                let count = hardware::enable_pwm(start, delay)?;
                PWM_START.store(count, Relaxed);
                if after == Phase::Restart {
                    // Read back the preloads now. A bad first pin sample must
                    // shut down immediately, even during this gate-off test.
                    bench.report.restart_count = count;
                    bench.report.restart[2] = hardware::restart_snapshot(0);
                }
            }
            _ => (),
        }
    }
    Ok(())
}

#[cortex_m_rt::interrupt]
fn ADC() {
    static mut LAST: Option<u32> = None;
    static mut STATE: Option<(Bench, Startup)> = None;
    let start = DWT::cycle_count();
    let count = TIM1.cnt().read().0;
    let down = TIM1.cr1().read().0 & 16 != 0;
    let stamp = TIM5.cnt().read().wrapping_mul(2);
    let (bench, startup) = STATE.get_or_insert_with(Default::default);
    let phase = bench.report.phase;
    let pins = hardware::pins(phase);
    let a = ADC1.sr().read().0;
    let b = ADC2.sr().read().0;
    let sample = Sample {
        b: ADC1.jdr(0).read().0 as u16,
        c: ADC2.jdr(0).read().0 as u16,
        bus: ADC1.jdr(1).read().0 as u16,
        rotor: 0,
    };
    ADC1.sr().write(|w| w.0 = 0);
    ADC2.sr().write(|w| w.0 = 0);
    let tick = TICKS.fetch_add(1, Relaxed).wrapping_add(1);
    let previous = LAST.replace(stamp);
    if FAULT.load(Relaxed) == 0 {
        let result = (|| {
            pins.check()?;
            if !hardware::timer(phase.pwm()) {
                return Err(Fault::Pwm);
            }
            if a & b & 4 == 0 || (a | b) & 32 != 0 {
                return Err(Fault::Deadline);
            }
            if let Some(p) = previous {
                timing::interval(p, stamp)?;
            }
            let delay = timing::latency(down, count)?;
            if let Some(i) = bench.restart_stage() {
                let word = xdrive_control::telemetry::aperture_word(phase, count, down, pins);
                if phase == Phase::Restart {
                    bench.report.restart[i][0] = word;
                } else {
                    bench.report.restart[i] = hardware::restart_snapshot(word);
                }
                bench.report.check_restart_compare()?;
            }
            let sensing = bench.needs_angle();
            COMMAND.take_with(|cmd| cycle(bench, startup, tick, sample, cmd, start, delay))?;
            // Keep USB copies off PWM startup, the SPI carrier and motion handoff.
            // USB cannot issue another READ until we reply.
            if REQUESTED.load(Acquire)
                && !((phase.pwm() || bench.report.phase.pwm()) && sensing)
                && !BUSY.load(Acquire)
            {
                REQUESTED.store(false, Relaxed);
                publish(&bench.report);
            }
            if (ADC1.sr().read().0 | ADC2.sr().read().0) & 4 != 0 {
                return Err(Fault::Deadline);
            }
            let total = delay + DWT::cycle_count().wrapping_sub(start);
            if phase.pwm() {
                let stage = if sensing { &SENSE_MAX } else { &CONTROL_MAX };
                stage.fetch_max(total, Relaxed);
            }
            WORST.fetch_max(total, Relaxed);
            timing::budget(0, total)
        })();
        if let Err(f) = result {
            latch(f);
        }
    }
    if FAULT.load(Relaxed) != 0 {
        hardware::shutdown();
        if phase != Phase::Halt {
            // Shutdown first. Retain the original sample, never the safe
            // levels read on subsequent interrupts while the fault is latched.
            if FAULT.load(Relaxed) == Fault::Aperture as u32 + 1 {
                APERTURE.store(
                    xdrive_control::telemetry::aperture_word(phase, count, down, pins),
                    Relaxed,
                );
            }
            BAD_TICK.store(tick, Relaxed);
            bench.report.tick = tick;
            bench.report.phase = Phase::Halt;
            bench.report.checked = false;
            bench.report.ready = false;
        }
        COMMAND.take();
        OFF.store(hardware::disabled(), Release);
        if REQUESTED.swap(false, Acquire) {
            publish(&bench.report);
        }
        if !hardware::disabled() {
            return;
        }
    }
    hardware::feed();
}
