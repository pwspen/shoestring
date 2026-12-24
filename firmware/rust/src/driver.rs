//! DRV8301 register sequence, one exchange per carrier. The reply belongs
//! to the previous transaction. Require reset defaults before either write.
use crate::Fault;
use crate::limits::{offsets as o, within};

pub const START: u32 = 240; // unit: carriers before the first DRV8301 exchange
// fixed: DRV8301 gain 80 V/V and latched overcurrent at 60 mV VDS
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
    /// Encoder and driver share SPI. The first angle after configuration
    /// spans all the skipped conversions plus the current carrier.
    pub fn angle_interval(age: u32) -> i32 {
        if age == START + WORDS.len() as u32 {
            WORDS.len() as i32 + 1
        } else {
            1
        }
    }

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
            1 | 5..=7 | 12 => reply == 0, // unit: register sequence positions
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
            if !within(x, o::ADC) {
                return Err(Fault::Offset);
            }
            self.lo[i] = self.lo[i].min(x);
            self.hi[i] = self.hi[i].max(x);
            if i32::from(self.hi[i] - self.lo[i]) > o::NOISE_ADC {
                return Err(Fault::Noise);
            }
            self.sums[i] += u32::from(x);
        }
        self.count += 1;
        if i32::from(self.count) != o::SAMPLES {
            return Ok(None);
        }
        let [b, c] = self.sums.map(|n| n as f32 / o::SAMPLES as f32);
        let mean = |[low, high]: [i32; 2]| low as f32..=high as f32;
        if !mean(o::MEAN_B_ADC).contains(&b) || !mean(o::MEAN_C_ADC).contains(&c) {
            return Err(Fault::Offset);
        }
        Ok(Some([b, c]))
    }
}
