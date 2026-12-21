//! The foreground serializes an ADC snapshot. No allocation or float formatting.
use crate::bench::{Phase, Report};
use core::{
    f32::consts::TAU,
    fmt::{self, Write},
};

#[derive(Default, Clone, Copy)]
pub struct Frame {
    pub sample: Report,
    pub worst: u32,
    pub disturbance: i32,
    pub ramp: i32,
    pub flags: u32,
    pub off: bool,
    pub fault: u32,
}
impl Frame {
    pub fn write(&self, reply: &mut impl Write) -> fmt::Result {
        let s = self.sample;
        let real = matches!(s.phase, Phase::Drive | Phase::Stopping | Phase::Halt);
        let milli = |x: f32| if real { (x * 1000.) as i32 } else { 0 };
        write!(reply, "RUST1 {}", s.tick)?;
        for n in [
            s.phase as i32,
            i32::from(s.ready),
            i32::from(s.checked),
            i32::from(s.rotor),
            (s.position as f32 * (360000. / 131072.)) as i32,
            (s.speed * (60000. / TAU)) as i32,
            milli(s.current.q),
            milli(s.current.d),
            milli(s.request),
            i32::from(s.bus),
            self.worst as i32,
        ] {
            write!(reply, " {n}")?;
        }
        write!(reply, " {}", s.run)?;
        for n in [
            i32::from(s.warnings),
            milli(s.voltage.d),
            milli(s.voltage.q),
            s.thresholds[0].max(1),
            s.thresholds[1].max(1),
            if real { self.disturbance } else { 0 },
            milli(s.headroom),
            (s.exposure * 1000.) as i32,
            if real { self.flags as i32 } else { 0 },
            if real { self.ramp } else { 0 },
            i32::from(self.off),
            self.fault as i32,
        ] {
            write!(reply, " {n}")?;
        }
        writeln!(reply)
    }
}
