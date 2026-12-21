//! SI units. Shaft quantities refer to the gearbox output unless named rotor.
use crate::{DT, Fault, current::Dq};

#[derive(Clone, Copy)]
pub struct Motor {
    pub pairs: u16,
    pub ratio: f32,
    pub resistance: f32,
    pub inductance: Dq,
    pub output_nm_per_a: f32,
    pub rotor_inertia: f32,
    pub load_inertia: f32,
}
impl Motor {
    /// Provisional GIM8108-8 parameters. The inertia proxy is from the -6.
    pub const BENCH: Self = Self {
        pairs: 21,
        ratio: 8.,
        resistance: 0.35,
        inductance: Dq {
            d: 0.000225,
            q: 0.000225,
        },
        output_nm_per_a: 1.,
        rotor_inertia: 0.00008,
        load_inertia: 0.,
    };
    pub fn inertia(self) -> f32 {
        self.rotor_inertia * self.ratio * self.ratio + self.load_inertia
    }
    pub fn gain(self) -> Result<f32, Fault> {
        let b = self.output_nm_per_a / self.inertia();
        if self.pairs == 0
            || self.load_inertia < 0.
            || ![
                self.resistance,
                self.inductance.d,
                self.inductance.q,
                self.ratio,
                self.rotor_inertia,
                self.output_nm_per_a,
                b,
            ]
            .iter()
            .all(|x| x.is_finite() && *x > 0.)
        {
            return Err(Fault::Config);
        }
        Ok(b)
    }
    pub fn flux(self) -> f32 {
        self.output_nm_per_a / (1.5 * self.ratio * self.pairs as f32)
    }
    /// Forward Euler PMSM step for the shadow prediction and host plant.
    pub fn predict(self, i: Dq, v: Dq, rotor_rad_s: f32) -> Dq {
        let omega = self.pairs as f32 * rotor_rad_s;
        let l = self.inductance;
        Dq {
            d: i.d + DT * (v.d - self.resistance * i.d + omega * l.q * i.q) / l.d,
            q: i.q + DT * (v.q - self.resistance * i.q - omega * (l.d * i.d + self.flux())) / l.q,
        }
    }
}
