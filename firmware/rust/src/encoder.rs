//! MT6701 framing and one-time acquisition before idle qualification.
use crate::Fault;
use crate::limits::encoder::{STARTUP_CLEAN_TICKS, STARTUP_DEADLINE_TICKS};

/// 18 payload bits followed by CRC6 (x⁶ + x + 1).
pub fn encoder(word: u32) -> Result<u16, Fault> {
    // Fold one six-bit group at a time. Multiplying by x^6 modulo
    // x^6 + x + 1 is a shift and XOR, with at most one carry to reduce.
    let fold = |v: u32| (v << 1) ^ v ^ ((v >> 5) * 0x43);
    let high = fold((word >> 18) & 63);
    let mid = fold(high ^ ((word >> 12) & 63));
    let crc = fold(mid ^ ((word >> 6) & 63));
    if word >= 0xffffff || word & 63 != crc || (word >> 6) & 11 != 0 {
        return Err(Fault::Encoder);
    }
    Ok((word >> 10) as u16)
}

/// No position is published until a full millisecond of clean frames.
/// The counters stop at acquisition, independent of the wrapping ADC tick.
#[derive(Default)]
pub struct Startup {
    attempts: u32,
    clean: u32,
}

impl Startup {
    pub fn sample(&mut self, word: u32) -> Result<Option<u16>, Fault> {
        const REQUIRED: u32 = STARTUP_CLEAN_TICKS as u32;
        if self.clean == REQUIRED {
            return encoder(word).map(Some);
        }
        self.attempts += 1;
        match encoder(word) {
            Ok(angle) => {
                self.clean += 1;
                if self.clean == REQUIRED {
                    return Ok(Some(angle));
                }
            }
            Err(_) => self.clean = 0,
        }
        if self.attempts >= STARTUP_DEADLINE_TICKS as u32 {
            return Err(Fault::EncoderStart);
        }
        Ok(None)
    }
}
