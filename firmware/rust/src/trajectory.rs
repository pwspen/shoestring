//! Finite output references. USB fills RAM only while idle, before publishing
//! a checked command. No allocation, parsing or interpolation on the carrier.
use crate::{
    command::{self, Command},
    limits,
    protocol::trajectory as wire,
};
use core::sync::atomic::{AtomicI16, Ordering::Relaxed};

const SIZE: usize = limits::trajectory::SAMPLES as usize;
static WORDS: [AtomicI16; SIZE] = [const { AtomicI16::new(0) }; SIZE];

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) struct Plan {
    pub mode: u32,
    pub duration: u32,
    quantum: i32,
    checksum: u32,
    pub peak: i32,
}
impl Plan {
    /// A looped plan starts over after its last sample. Others end there.
    pub fn value(self, ms: u32, looped: bool) -> Option<i32> {
        let ms = if looped { ms % self.duration } else { ms };
        if ms >= self.duration {
            return None;
        }
        let sample = i32::from(WORDS[ms as usize].load(Relaxed)).checked_mul(self.quantum)?;
        (sample.unsigned_abs() <= self.peak as u32).then_some(sample)
    }
}

/// Single USB foreground writer. Reset on each new connection.
#[derive(Default)]
pub struct Upload {
    len: usize,
    crc: u32,
    peak: i32,
}
impl Upload {
    pub fn append(&mut self, line: &[u8]) {
        if self.chunk(line).is_none() {
            *self = Self::default();
        }
    }

    fn chunk(&mut self, line: &[u8]) -> Option<()> {
        let (offset, data) = core::str::from_utf8(line).ok()?.split_once(' ')?;
        let offset = offset.parse::<usize>().ok()?;
        if offset == 0 {
            *self = Self::default();
        }
        if offset != self.len || data.is_empty() || !data.len().is_multiple_of(4) {
            return None;
        }
        let mut crc = !self.crc;
        for word in data.as_bytes().as_chunks::<4>().0 {
            let mut bytes = [0; 2];
            for (byte, pair) in bytes.iter_mut().zip(word.as_chunks::<2>().0) {
                *byte = u8::from_str_radix(core::str::from_utf8(pair).ok()?, 16).ok()?;
                crc ^= u32::from(*byte);
                for _ in 0..u8::BITS {
                    crc = (crc >> 1) ^ (0xedb8_8320 & (crc & 1).wrapping_neg());
                }
            }
            let value = i16::from_le_bytes(bytes);
            WORDS.get(self.len)?.store(value, Relaxed);
            self.peak = self.peak.max(i32::from(value).abs());
            self.len += 1;
        }
        self.crc = !crc;
        Some(())
    }

    pub fn command(&self, line: &[u8]) -> Option<Command> {
        let mut fields = core::str::from_utf8(line).ok()?.split(' ');
        let header: [u32; wire::LEN] = command::read(&mut fields)?;
        let duration = header[wire::DURATION];
        let quantum = i32::try_from(header[wire::QUANTUM]).ok()?;
        if quantum == 0
            || duration == 0
            || duration as usize != self.len
            || header[wire::CHECKSUM] != self.crc
        {
            return None;
        }
        let plan = Plan {
            mode: header[wire::MODE],
            duration,
            quantum,
            checksum: self.crc,
            peak: self.peak.checked_mul(quantum)?,
        };
        command::planned(fields, plan)
    }
}
