//! The drive's full state, once per millisecond, on its way to the PC.
//!
//! TIM2 adds records and the USB foreground takes them. Nothing is kept on the
//! board beyond a USB stall. A full ring drops the newest records, which the
//! PC sees as a jump in `tick`. The layout is `[record]` in protocol.toml.
use crate::{
    bench::Report,
    limits::stream,
    motion::{Feedback, Motion},
    protocol::record as at,
};
use core::sync::atomic::{
    AtomicU32,
    Ordering::{Acquire, Relaxed, Release},
};

pub type Record = [u32; at::LEN];

/// What the ADC knows at the end of a window, before TIM2 answers it.
#[derive(Clone, Copy)]
pub struct Carrier {
    words: Record,
}

impl Carrier {
    pub fn new(s: &Report) -> Self {
        let mut words = [0; at::LEN];
        words[at::TICK] = s.tick;
        words[at::FLAGS] = u32::from(s.warnings) << 8;
        words[at::COUNTS] = s.teach as u32;
        for (at, value) in [
            (at::D, s.current.d),
            (at::Q_VOLTAGE, s.voltage.q),
            (at::D_VOLTAGE, s.voltage.d),
            (at::HEADROOM, s.headroom),
            (at::BUS, f32::from(s.bus) * crate::current::V_PER_COUNT),
        ] {
            words[at] = value.to_bits();
        }
        Self { words }
    }

    /// Add the window's mean current and the controller's answer to it.
    pub fn finish(mut self, input: &Feedback, control: &Motion, request: f32) -> Record {
        self.words[at::FLAGS] |= u32::from(control.constraints());
        for (at, value) in [
            (at::Q, input.mean_q),
            (at::REQUEST, request),
            (at::REFERENCE, control.tracked()),
            (at::SPEED, control.speed()),
            (at::DISTURBANCE, control.disturbance()),
            (at::MODEL, control.feed()),
        ] {
            self.words[at] = value.to_bits();
        }
        self.words
    }
}

const SIZE: usize = stream::RECORDS as usize;
// A LOG reply counts its records in one byte.
const _: () = assert!(SIZE <= u8::MAX as usize);

/// One writer and one reader, neither of which ever waits for the other.
pub struct Ring {
    records: [[AtomicU32; at::LEN]; SIZE],
    written: AtomicU32,
    read: AtomicU32,
}

impl Default for Ring {
    fn default() -> Self {
        Self::new()
    }
}

impl Ring {
    pub const fn new() -> Self {
        Self {
            records: [const { [const { AtomicU32::new(0) }; at::LEN] }; SIZE],
            written: AtomicU32::new(0),
            read: AtomicU32::new(0),
        }
    }

    /// Records waiting. Only the writer can raise this after the call.
    pub fn len(&self) -> usize {
        let written = self.written.load(Acquire);
        written.wrapping_sub(self.read.load(Acquire)) as usize
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    fn cell(&self, n: u32) -> &[AtomicU32; at::LEN] {
        &self.records[n as usize % SIZE]
    }

    /// False if the ring is full and the record is lost.
    pub fn push(&self, record: Record) -> bool {
        if self.len() == SIZE {
            return false;
        }
        let n = self.written.load(Relaxed);
        for (cell, word) in self.cell(n).iter().zip(record) {
            cell.store(word, Relaxed);
        }
        self.written.store(n.wrapping_add(1), Release);
        true
    }

    pub fn pop(&self) -> Option<Record> {
        if self.is_empty() {
            return None;
        }
        let n = self.read.load(Relaxed);
        let record = core::array::from_fn(|i| self.cell(n)[i].load(Relaxed));
        self.read.store(n.wrapping_add(1), Release);
        Some(record)
    }
}
