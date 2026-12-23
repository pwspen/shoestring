#![no_std]

pub fn signed(raw: u32) -> i32 {
    ((raw << 8) as i32) >> 8
}

pub fn checksum(bytes: &[u8]) -> u8 {
    !bytes.iter().copied().fold(0u8, u8::wrapping_add)
}

pub fn packet<'a>(buf: &'a mut [u8; 16], id: u8, op: u8, args: &[u8]) -> &'a [u8] {
    let end = 5 + args.len();
    buf[..5].copy_from_slice(&[255, 255, id, args.len() as u8 + 2, op]);
    buf[5..end].copy_from_slice(args);
    buf[end] = checksum(&buf[2..end]);
    &buf[..=end]
}

// STS registers 33 through 57 inclusive.
#[derive(Debug, PartialEq)]
pub struct State {
    pub mode: u8,
    pub torque: u8,
    pub goal: u16,
    pub speed: u16,
    pub pos: u16,
    pub error: u8,
}

pub fn decode(id: u8, b: &[u8]) -> Option<State> {
    if b.len() != 31 || b[..4] != [255, 255, id, 27] || checksum(&b[2..]) != 0 {
        return None;
    }
    let reg = |n: usize| b[5 + n - 33];
    let word = |n| u16::from_le_bytes([reg(n), reg(n + 1)]);
    Some(State {
        mode: reg(33),
        torque: reg(40),
        goal: word(42),
        speed: word(46),
        pos: word(56),
        error: b[4],
    })
}

impl State {
    pub fn jog(&self, delta: i16) -> Option<[u8; 8]> {
        if self.mode != 0
            || self.error != 0
            || self.torque > 1
            || self.pos > 4095
            || !(1..=64).contains(&delta.unsigned_abs())
        {
            return None;
        }
        let goal = self.pos.checked_add_signed(delta)?;
        if goal > 4095 {
            return None;
        }
        let [lo, hi] = goal.to_le_bytes();
        // Acceleration, goal, time, speed (about 8.8 degrees/s).
        Some([41, 5, lo, hi, 0, 0, 100, 0])
    }
}

#[derive(Debug, PartialEq)]
pub enum Action {
    Watch,
    Off,
    Jog(i16),
}

pub fn parse(bytes: &[u8]) -> Option<(u8, Action)> {
    let mut fields = core::str::from_utf8(bytes).ok()?.split_ascii_whitespace();
    let cmd = fields.next()?;
    let id = fields.next()?.parse().ok()?;
    if id >= 254 {
        return None;
    }
    let action = match cmd {
        "watch" => Action::Watch,
        "off" => Action::Off,
        "jog" => Action::Jog(fields.next()?.parse().ok()?),
        _ => return None,
    };
    fields.next().is_none().then_some((id, action))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn counts() {
        assert_eq!(signed(0xffffff), -1);
        assert_eq!(signed(0x800000), -8388608);
        assert_eq!(signed(0x7fffff), 8388607);
    }
    #[test]
    fn commands() {
        assert_eq!(parse(b"jog 1 -12"), Some((1, Action::Jog(-12))));
        for bad in [
            b"off 254".as_slice(),
            b"jog 255 1",
            b"jog 3",
            b"watch 1 extra",
        ] {
            assert_eq!(parse(bad), None);
        }
        assert_eq!(
            packet(&mut [0; 16], 1, 3, &[40, 0]),
            [255, 255, 1, 4, 3, 40, 0, 207]
        );
    }
    #[test]
    fn feedback() {
        let mut b = [0; 31];
        b[..4].copy_from_slice(&[255, 255, 3, 27]);
        b[29] = 8;
        b[30] = checksum(&b[2..30]);
        let mut s = decode(3, &b).unwrap();
        assert_eq!(s.pos, 2048);
        assert_eq!(s.jog(-1), Some([41, 5, 255, 7, 0, 0, 100, 0]));
        assert!(s.jog(65).is_none());
        s.mode = 1;
        assert!(s.jog(1).is_none());
        s.mode = 0;
        s.pos = 4095;
        assert!(s.jog(1).is_none());
        assert!(decode(2, &b).is_none());
        b[4] = 1;
        assert!(decode(3, &b).is_none());
    }
}
