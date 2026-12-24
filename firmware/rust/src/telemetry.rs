//! The foreground serializes an ADC snapshot. No allocation or float formatting.
use crate::bench::{Phase, Report};
use core::{
    f32::consts::TAU,
    fmt::{self, Write},
};

// Avoid pulling general integer formatting into the flash image.
pub fn decimal(out: &mut impl Write, mut n: u32) -> fmt::Result {
    let mut digits = [0; 10];
    let mut i = digits.len();
    loop {
        i -= 1;
        digits[i] = b'0' + (n % 10) as u8;
        n /= 10;
        if n == 0 {
            break;
        }
    }
    for &digit in &digits[i..] {
        out.write_char(char::from(digit))?;
    }
    Ok(())
}
fn field(out: &mut impl Write, n: i32) -> fmt::Result {
    out.write_str(if n < 0 { " -" } else { " " })?;
    decimal(out, n.unsigned_abs())
}

#[derive(Default, Clone, Copy)]
pub struct Snapshot {
    pub sample: Report,
    pub worst: u32,
    pub upper: i32,
    pub disturbance: i32,
    pub ramp: i32,
    pub flags: u32,
    pub off: bool,
    pub fault: u32,
}
impl Snapshot {
    /// Join the independently published observer reading only in USB foreground.
    pub fn write(
        &self,
        reply: &mut impl Write,
        live: Option<(u32, crate::experiment::Reading)>,
    ) -> fmt::Result {
        let s = self.sample;
        let real = matches!(s.phase, Phase::Drive | Phase::Stopping | Phase::Halt);
        let milli = |x: f32| if real { (x * 1000.) as i32 } else { 0 };
        reply.write_str("RUST1 ")?;
        decimal(reply, s.tick)?;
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
            field(reply, n)?;
        }
        reply.write_char(' ')?;
        decimal(reply, s.run)?;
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
            field(reply, n)?;
        }
        if s.phase == Phase::Idle && s.checked {
            field(reply, s.teach)?;
        }
        if s.balance && (real || (s.checked && s.phase == Phase::Idle)) {
            reply.write_str(if s.learning { " LEARN2 " } else { " BAL " })?;
            decimal(reply, crate::balance_coefficients::DESIGN)?;
            field(reply, self.upper)?;
        }
        if s.phase == Phase::Drive
            && let Some(v) = s.reference
        {
            reply.write_str(" PATH")?;
            field(reply, v)?;
        }
        if s.phase == Phase::Idle && s.checked && s.formula_checked {
            reply.write_str(" PATH")?;
        }
        if let Some((run, lab)) = live
            && s.phase == Phase::Drive
            && s.run == run
        {
            reply.write_str(" LAB ")?;
            decimal(reply, lab.tick)?;
            reply.write_char(' ')?;
            decimal(reply, lab.event)?;
            for n in [lab.requested, lab.masked, lab.peak, lab.recovery]
                .into_iter()
                .chain(lab.estimates)
                .chain(lab.speeds)
            {
                field(reply, n)?;
            }
        }
        if s.checked && matches!(s.phase, Phase::Idle | Phase::Drive) && live.is_none() {
            reply.write_str(" REF ")?;
            decimal(reply, s.epoch)?;
            field(
                reply,
                if s.phase == Phase::Idle {
                    s.teach
                } else {
                    s.drive_origin
                },
            )?;
        }
        reply.write_char('\n')
    }
}
