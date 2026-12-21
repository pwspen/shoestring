//! ADC is the sole timer writer. TIM2 is a software-pended lower priority IRQ.
//! USB reads independent counters, never locks the sampling path.
use crate::hardware;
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
    motion::{Feedback, Motion},
    rehearsal::{self, Rehearsal},
    timing,
};

struct Profile {
    ticks: AtomicU32,
    adc: AtomicU32,
    bus: AtomicU32,
    angle: AtomicU32,
    bad_frames: AtomicU32,
    spi: AtomicU32,
    foc: AtomicU32,
    compute: AtomicU32,
    total: AtomicU32,
    motion: AtomicU32,
    late: AtomicU32,
    deadline: AtomicU32,
    fault: AtomicU32,
}
static STATS: Profile = Profile {
    ticks: AtomicU32::new(0),
    adc: AtomicU32::new(0),
    bus: AtomicU32::new(0),
    angle: AtomicU32::new(u32::MAX),
    bad_frames: AtomicU32::new(0),
    spi: AtomicU32::new(0),
    foc: AtomicU32::new(0),
    compute: AtomicU32::new(0),
    total: AtomicU32::new(0),
    motion: AtomicU32::new(0),
    late: AtomicU32::new(0),
    deadline: AtomicU32::new(0),
    fault: AtomicU32::new(0),
};
fn latch(f: Fault) {
    let _ = STATS
        .fault
        .compare_exchange(0, f as u32 + 1, Relaxed, Relaxed);
}
pub fn report(reply: &mut impl Write) {
    let s = &STATS;
    let adc = s.adc.load(Relaxed);
    writeln!(
        reply,
        concat!(
            "REHEARSE off={} ticks={} b={} c={} bus={} angle={} bad_frames={}",
            " spi_max={} foc_max={} compute_max={} total_max={} motion_max={}",
            " late={} deadline={} fault={} synthetic_ma={} disturbance_mrad_s2={}"
        ),
        u8::from(hardware::disabled()),
        s.ticks.load(Relaxed),
        adc & 65535,
        adc >> 16,
        s.bus.load(Relaxed),
        s.angle.load(Relaxed),
        s.bad_frames.load(Relaxed),
        s.spi.load(Relaxed),
        s.foc.load(Relaxed),
        s.compute.load(Relaxed),
        s.total.load(Relaxed),
        s.motion.load(Relaxed),
        s.late.load(Relaxed),
        s.deadline.load(Relaxed),
        s.fault.load(Relaxed),
        (f32::from_bits(REQUEST.load(Relaxed)) * 1000.) as i32,
        DISTURBANCE.load(Relaxed) as i32
    )
    .unwrap();
}

pub fn start() {
    if !hardware::init() {
        latch(Fault::Config);
        return;
    }
    interrupt::ADC.set_priority(Priority::P0);
    interrupt::TIM2.set_priority(Priority::P2);
    interrupt::ADC.unpend();
    interrupt::TIM2.unpend();
    // SAFETY: both handlers and their private state are installed. TIM2
    // is reserved exclusively for software dispatch and has no timer source.
    unsafe {
        interrupt::ADC.enable();
        interrupt::TIM2.enable();
    }
    TIM1.cr1().modify(|w| w.0 |= 1);
}

// One outstanding complete 1 ms window at a time. Acquire/release on BUSY
// publishes all fields together. A missed window latches Stale.
static BUSY: AtomicBool = AtomicBool::new(false);
static COUNTS: AtomicU32 = AtomicU32::new(0);
static MEAN: AtomicU32 = AtomicU32::new(0);
static RAIL: AtomicU32 = AtomicU32::new(0);
static HEAT: AtomicU32 = AtomicU32::new(0);
static REQUEST: AtomicU32 = AtomicU32::new(0);
static DISTURBANCE: AtomicU32 = AtomicU32::new(0);
#[cortex_m_rt::interrupt]
fn TIM2() {
    static mut CONTROL: Option<Motion> = None;
    if !BUSY.load(Acquire) {
        return;
    }
    let start = DWT::cycle_count();
    let control = CONTROL.get_or_insert_with(|| rehearsal::controller().unwrap());
    let input = Feedback {
        counts: COUNTS.load(Relaxed) as i32,
        mean_q: f32::from_bits(MEAN.load(Relaxed)),
        rail_samples: RAIL.load(Relaxed) as u8,
        heat: f32::from_bits(HEAT.load(Relaxed)),
    };
    match control.step(input) {
        Ok(q) => REQUEST.store(q.to_bits(), Release),
        Err(f) => latch(f),
    }
    DISTURBANCE.store((control.disturbance() * 1000.) as i32 as u32, Relaxed);
    STATS
        .motion
        .fetch_max(DWT::cycle_count().wrapping_sub(start), Relaxed);
    BUSY.store(false, Release);
}

fn tick(shadow: &mut Rehearsal) -> Result<[u16; 3], Fault> {
    let request = f32::from_bits(REQUEST.load(Acquire));
    let t = DWT::cycle_count();
    let (rotor, out) = shadow.current(request)?;
    STATS
        .foc
        .fetch_max(DWT::cycle_count().wrapping_sub(t), Relaxed);
    if let Some(window) = shadow.observe(request, rotor, &out)? {
        if BUSY.load(Acquire) {
            return Err(Fault::Stale);
        }
        COUNTS.store(window.counts as u32, Relaxed);
        MEAN.store(window.mean_q.to_bits(), Relaxed);
        RAIL.store(u32::from(window.rail_samples), Relaxed);
        HEAT.store(window.heat.to_bits(), Relaxed);
        BUSY.store(true, Release);
        interrupt::TIM2.pend();
    }
    Ok(out.duty)
}

#[cortex_m_rt::interrupt]
fn ADC() {
    static mut LAST: Option<u32> = None;
    static mut SHADOW: Option<Rehearsal> = None;
    let start = DWT::cycle_count();
    let count = TIM1.cnt().read().0;
    let down = TIM1.cr1().read().0 & 16 != 0;
    let stamp = TIM5.cnt().read().wrapping_mul(2);
    let a = ADC1.sr().read().0;
    let b = ADC2.sr().read().0;
    let raw = ADC1.jdr(0).read().0 | (ADC2.jdr(0).read().0 << 16);
    let bus = ADC1.jdr(1).read().0;
    ADC1.sr().write(|w| w.0 = 0);
    ADC2.sr().write(|w| w.0 = 0);
    let s = &STATS;
    s.adc.store(raw, Relaxed);
    s.bus.store(bus, Relaxed);
    s.ticks.fetch_add(1, Relaxed);
    if !hardware::disabled() {
        latch(Fault::Pwm);
        TIM1.cr1().modify(|w| w.0 &= !1);
        return;
    }
    let latency = timing::latency(down, count);
    if LAST
        .replace(stamp)
        .is_some_and(|p| timing::interval(p, stamp).is_err())
        || latency.is_err()
        || a & b & 4 == 0
        || (a | b) & 32 != 0
    {
        s.deadline.fetch_add(1, Relaxed);
    }
    let spi = DWT::cycle_count();
    if let Some(angle) = hardware::rotor() {
        s.angle.store(u32::from(angle), Relaxed);
    } else {
        s.bad_frames.fetch_add(1, Relaxed);
    }
    s.spi
        .fetch_max(DWT::cycle_count().wrapping_sub(spi), Relaxed);
    let elapsed = || DWT::cycle_count().wrapping_sub(start) + latency.unwrap_or(timing::PERIOD);
    if s.fault.load(Relaxed) != 0 {
        return;
    }
    let duty = match tick(SHADOW.get_or_insert_with(|| Rehearsal::new().unwrap())) {
        Ok(d) => d,
        Err(f) => {
            latch(f);
            return;
        }
    };
    let compute = elapsed();
    if compute <= 43 * timing::MHZ {
        for (k, value) in duty.into_iter().enumerate() {
            TIM1.ccr(k).write(|w| w.0 = u32::from(value));
        }
    }
    s.compute.fetch_max(compute, Relaxed);
    if (ADC1.sr().read().0 | ADC2.sr().read().0) & 4 != 0 {
        s.deadline.fetch_add(1, Relaxed);
    }
    let total = elapsed();
    s.total.fetch_max(total, Relaxed);
    if timing::budget(compute, total).is_err() {
        s.late.fetch_add(1, Relaxed);
    }
}
