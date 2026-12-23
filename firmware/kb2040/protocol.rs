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

// STS registers 33 through 61 inclusive.
#[derive(Debug, PartialEq)]
pub struct State {
    pub mode: u8,
    pub torque: u8,
    pub goal: u16,
    pub speed: u16,
    pub pos: u16,
    pub error: u8,
    pub load: i16,
}

pub fn decode(id: u8, b: &[u8]) -> Option<State> {
    if b.len() != 35 || b[..4] != [255, 255, id, 31] || checksum(&b[2..]) != 0 {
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
        load: {
            let raw = word(60);
            let magnitude = (raw & 0x3ff) as i16;
            if raw & 0x400 != 0 {
                -magnitude
            } else {
                magnitude
            }
        },
    })
}

impl State {
    pub fn valid(&self) -> bool {
        self.mode == 0 && self.error == 0 && self.torque <= 1 && self.pos <= 4095
    }

    pub fn jog(&self, delta: i16) -> Option<u16> {
        if !self.valid() || !(1..=64).contains(&delta.unsigned_abs()) {
            return None;
        }
        self.pos.checked_add_signed(delta).filter(|v| *v <= 4095)
    }

    // Refresh before deceleration near the target. Keep the target finite even
    // if the MCU or servo bus fails and a hold cannot be delivered.
    pub fn drive(&self, speed: i16) -> Option<u16> {
        if !self.valid() || !(10..=100).contains(&speed.unsigned_abs()) {
            return None;
        }
        let lead = (i32::from(self.goal) - i32::from(self.pos)) * i32::from(speed.signum());
        if self.torque == 1
            && self.speed == speed.unsigned_abs()
            && self.goal <= 4095
            && (22..=40).contains(&lead)
        {
            return Some(self.goal);
        }
        let target = self
            .pos
            .saturating_add_signed(40 * speed.signum())
            .min(4095);
        (target != self.pos).then_some(target)
    }
}

pub fn goal_bytes(goal: u16, speed: u16) -> [u8; 8] {
    let [lo, hi] = goal.to_le_bytes();
    let [sl, sh] = speed.to_le_bytes();
    [41, 5, lo, hi, 0, 0, sl, sh]
}

pub const HOLD_MS: u64 = 250;

#[derive(Debug)]
pub struct Motion {
    pub id: u8,
    pub renewed: u64,
    pub anchor: u16,
    pub moved: u64,
    pub direction: i16,
}

impl Motion {
    pub fn expired(&self, now: u64) -> bool {
        now - self.renewed >= HOLD_MS
    }
    pub fn stalled(&mut self, now: u64, pos: u16) -> bool {
        if (i32::from(pos) - i32::from(self.anchor)) * i32::from(self.direction) >= 2 {
            self.anchor = pos;
            self.moved = now;
        }
        now - self.moved >= 1500
    }
}

#[derive(Debug, PartialEq)]
pub enum Action {
    Watch,
    Bench,
    Off,
    Jog(i16),
    Drive(i16),
    Renew(i16),
    Hold,
}

pub fn parse(bytes: &[u8]) -> Option<(u8, Action)> {
    let mut fields = core::str::from_utf8(bytes).ok()?.split_ascii_whitespace();
    let cmd = fields.next()?;
    let id = fields.next()?.parse().ok()?;
    if id >= 254 {
        return None;
    }
    let action = match cmd {
        "renew" => Action::Renew(fields.next()?.parse().ok()?),
        "drive" => Action::Drive(fields.next()?.parse().ok()?),
        "hold" => Action::Hold,
        "watch" => Action::Watch,
        "bench" => Action::Bench,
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
    fn watchdog() {
        let mut m = Motion {
            id: 1,
            renewed: 0,
            anchor: 200,
            moved: 0,
            direction: -1,
        };
        assert!(!m.expired(249));
        assert!(m.expired(250));
        assert!(!m.stalled(1300, 198));
        assert!(m.stalled(2800, 199));
        assert_eq!(parse(b"drive 1 -40"), Some((1, Action::Drive(-40))));
        assert_eq!(parse(b"hold 1"), Some((1, Action::Hold)));
    }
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
        let mut b = [0; 35];
        b[..4].copy_from_slice(&[255, 255, 3, 31]);
        b[29] = 8;
        b[32] = 123;
        b[33] = 4;
        b[34] = checksum(&b[2..34]);
        let mut s = decode(3, &b).unwrap();
        assert_eq!(s.pos, 2048);
        assert_eq!(s.load, -123);
        assert_eq!(s.jog(-1), Some(2047));
        assert_eq!(goal_bytes(2047, 100), [41, 5, 255, 7, 0, 0, 100, 0]);
        assert_eq!(s.drive(40), Some(2088));
        assert_eq!(s.drive(-10), Some(2008));
        assert!(s.drive(101).is_none());
        assert!(s.drive(0).is_none());
        s.torque = 1;
        s.speed = 40;
        s.goal = 2088;
        s.pos = 2060;
        assert_eq!(s.drive(40), Some(2088));
        s.pos = 2068;
        assert_eq!(s.drive(40), Some(2108));
        assert_eq!(s.drive(-40), Some(2028));
        assert!(s.jog(65).is_none());
        s.mode = 1;
        assert!(s.drive(40).is_none());
        assert!(s.jog(1).is_none());
        s.mode = 0;
        s.pos = 4095;
        assert!(s.drive(40).is_none());
        assert!(s.jog(1).is_none());
        assert!(decode(2, &b).is_none());
        b[4] = 1;
        assert!(decode(3, &b).is_none());
    }
}
