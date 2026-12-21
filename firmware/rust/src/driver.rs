//! DRV8301 register sequence, one exchange per carrier. The reply belongs
//! to the previous transaction. Require reset defaults before either write.
use crate::Fault;

pub const START: u32 = 240;
const WORDS: [u16; 13] = [
    0x8000, 0x8800, 0x9000, 0x9800, 0x8000, 0x1010, 0x180c, 0x9800, 0x9000, 0x8800, 0x9800, 0x8000,
    0x8000,
];

#[derive(Default)]
pub struct Calibration {
    index: usize,
    device: u16,
    sums: [u32; 2],
    lo: [u16; 2],
    hi: [u16; 2],
    count: u16,
}

impl Calibration {
    pub fn command(&self, age: u32) -> Option<u16> {
        if age == START + self.index as u32 {
            WORDS.get(self.index).copied()
        } else {
            None
        }
    }

    pub fn verify(&mut self, reply: u16) -> Result<(), Fault> {
        let valid = match self.index {
            0 => true,
            2 => {
                self.device = reply;
                reply & 0xfff0 == 0x0800
            }
            3 => reply == 0x1400,
            4 => reply == 0x1800,
            8 | 11 => reply == 0x180c, // gain 80
            9 => reply == 0x1010,      // latched OCP, 60 mV
            10 => reply == self.device,
            1 | 5..=7 | 12 => reply == 0,
            _ => false,
        };
        if !valid {
            return Err(Fault::Gain);
        }
        self.index += 1;
        Ok(())
    }

    pub fn sample(&mut self, pair: [u16; 2]) -> Result<Option<[f32; 2]>, Fault> {
        if self.index != WORDS.len() {
            return Err(Fault::Gain);
        }
        if self.count == 0 {
            self.lo = pair;
        }
        for (i, x) in pair.into_iter().enumerate() {
            if !(1792..=2304).contains(&x) {
                return Err(Fault::Offset);
            }
            self.lo[i] = self.lo[i].min(x);
            self.hi[i] = self.hi[i].max(x);
            if self.hi[i] - self.lo[i] > 36 {
                return Err(Fault::Noise);
            }
            self.sums[i] += u32::from(x);
        }
        self.count += 1;
        if self.count != 2048 {
            return Ok(None);
        }
        let [b, c] = self.sums.map(|n| n as f32 / 2048.);
        if !(1967.0..=2031.).contains(&b) || !(1929.0..=1993.).contains(&c) {
            return Err(Fault::Offset);
        }
        Ok(Some([b, c]))
    }
}
