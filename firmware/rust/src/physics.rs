//! Motor drag and a load of one or two links, in SI units at the gearbox output.
//!
//! The only copy of these equations. The firmware and its tests use f32. The
//! PC calls the same code with f64 through `firmware/python`. Every function
//! is pure, takes and returns plain values and never allocates, so a batch is
//! one call per lane and a port to CUDA can be compared lane by lane.
//!
//! Angles are absolute from hanging down and grow with positive motor torque.
use core::ops::{Add, Div, Mul, Neg, Sub};

pub trait Real:
    Copy
    + PartialOrd
    + Neg<Output = Self>
    + Add<Output = Self>
    + Sub<Output = Self>
    + Mul<Output = Self>
    + Div<Output = Self>
{
    fn new(x: f64) -> Self;
    fn sin_cos(self) -> (Self, Self);
    fn tanh(self) -> Self;
    fn exp(self) -> Self;
}

macro_rules! real {
    ($t:ty, $sin_cos:ident, $tanh:ident, $exp:ident) => {
        impl Real for $t {
            fn new(x: f64) -> Self {
                x as $t
            }
            fn sin_cos(self) -> (Self, Self) {
                libm::$sin_cos(self)
            }
            fn tanh(self) -> Self {
                libm::$tanh(self)
            }
            fn exp(self) -> Self {
                libm::$exp(self)
            }
        }
    };
}
real!(f32, sincosf, tanhf, expf);
real!(f64, sincos, tanh, exp);

/// Speed at which the extra low-speed drag has faded to 1/e: 2 rpm in rad/s.
pub const KNEE: f64 = core::f64::consts::TAU / 30.; // unit: rad/s

/// Friction of the motor and gearbox against its rotation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Drag<T> {
    /// N·m at any speed well above `transition`.
    pub sliding: T,
    /// N·m on top of `sliding` near rest.
    pub low_speed: T,
    /// Width of the reversal in rad/s.
    pub transition: T,
    /// N·m·s/rad.
    pub viscous: T,
}

impl<T: Real> Drag<T> {
    pub fn torque(self, speed: T) -> T {
        let slow = speed / T::new(KNEE);
        let level = self.sliding + self.low_speed * (-(slow * slow)).exp();
        level * (speed / self.transition).tanh() + self.viscous * speed
    }
}

/// A body on the shaft and, unless `link_inertia` is zero, a second link that
/// hangs freely from its end. The mass matrix is
/// `[[inertia, coupling·cos(bend)], [coupling·cos(bend), link_inertia]]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Load<T> {
    /// kg·m² at the shaft, rotor included.
    pub inertia: T,
    /// N·m at horizontal.
    pub gravity: T,
    /// kg·m².
    pub coupling: T,
    /// kg·m² about the hinge.
    pub link_inertia: T,
    /// N·m at horizontal.
    pub link_gravity: T,
    /// N·m·s/rad between the links.
    pub hinge: T,
}

/// The angle of a body in rad and its rate in rad/s.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Turn<T> {
    pub angle: T,
    pub speed: T,
}

/// The free link while only the shaft's motion is known. Its momentum about
/// the hinge stays continuous when the measured shaft speed jumps.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Swing<T> {
    pub angle: T,
    pub momentum: T,
}

impl<T: Real> Load<T> {
    pub fn linked(self) -> bool {
        self.link_inertia > T::new(0.)
    }

    /// The part of the inertia that a free link in line takes away.
    pub fn relief(self) -> T {
        if self.linked() {
            self.coupling * self.coupling / self.link_inertia
        } else {
            T::new(0.)
        }
    }

    /// Torque per acceleration at the shaft with the free link in line.
    pub fn resting_inertia(self) -> T {
        self.inertia - self.relief()
    }

    /// Torque that holds the shaft body against its weight.
    pub fn weight(self, angle: T) -> T {
        self.gravity * angle.sin_cos().0
    }

    /// Hinge torque and centrifugal pull on the free link, without the term
    /// from the shaft's acceleration.
    fn pull(self, shaft: Turn<T>, link: Turn<T>) -> T {
        let (sin, _) = (shaft.angle - link.angle).sin_cos();
        self.coupling * sin * shaft.speed * shaft.speed - self.link_gravity * link.angle.sin_cos().0
            + self.hinge * (shaft.speed - link.speed)
    }

    /// Torque the shaft needs to carry the free link along.
    pub fn reaction(self, shaft: Turn<T>, accel: T, link: Turn<T>) -> T {
        if !self.linked() {
            return T::new(0.);
        }
        let (sin, cos) = (shaft.angle - link.angle).sin_cos();
        let cross = self.coupling * cos;
        let turn = (self.pull(shaft, link) - cross * accel) / self.link_inertia;
        cross * turn
            + self.coupling * sin * link.speed * link.speed
            + self.hinge * (shaft.speed - link.speed)
    }

    /// Motor torque after drag that gives the shaft this motion.
    pub fn torque(self, shaft: Turn<T>, accel: T, link: Turn<T>) -> T {
        self.inertia * accel + self.weight(shaft.angle) + self.reaction(shaft, accel, link)
    }

    /// Accelerations of the shaft and the link under a motor torque after drag.
    pub fn accelerate(self, shaft: Turn<T>, link: Turn<T>, torque: T) -> (T, T) {
        let net = torque - self.weight(shaft.angle);
        if !self.linked() {
            return (net / self.inertia, T::new(0.));
        }
        let (sin, cos) = (shaft.angle - link.angle).sin_cos();
        let cross = self.coupling * cos;
        let base = net
            - self.coupling * sin * link.speed * link.speed
            - self.hinge * (shaft.speed - link.speed);
        let pull = self.pull(shaft, link);
        let determinant = self.inertia * self.link_inertia - cross * cross;
        (
            (self.link_inertia * base - cross * pull) / determinant,
            (self.inertia * pull - cross * base) / determinant,
        )
    }

    /// The free link's state for a known rate.
    pub fn swinging(self, shaft: Turn<T>, link: Turn<T>) -> Swing<T> {
        let (_, cos) = (shaft.angle - link.angle).sin_cos();
        Swing {
            angle: link.angle,
            momentum: self.link_inertia * link.speed + self.coupling * cos * shaft.speed,
        }
    }

    /// The free link's angle and rate beside a shaft moving like this.
    pub fn link(self, shaft: Turn<T>, swing: Swing<T>) -> Turn<T> {
        let (_, cos) = (shaft.angle - swing.angle).sin_cos();
        let speed = if self.linked() {
            (swing.momentum - self.coupling * cos * shaft.speed) / self.link_inertia
        } else {
            T::new(0.)
        };
        Turn {
            angle: swing.angle,
            speed,
        }
    }

    /// The free link `dt` later, by the midpoint rule. The shaft starts at
    /// this angle and turns at this mean speed.
    pub fn follow(self, shaft: Turn<T>, swing: Swing<T>, dt: T) -> Swing<T> {
        let change = |shaft: Turn<T>, swing| {
            let link = self.link(shaft, swing);
            let (sin, _) = (shaft.angle - link.angle).sin_cos();
            let force = self.coupling * sin * shaft.speed * link.speed
                - self.link_gravity * link.angle.sin_cos().0
                + self.hinge * (shaft.speed - link.speed);
            (link.speed, force)
        };
        let moved = |(speed, force), dt| Swing {
            angle: swing.angle + dt * speed,
            momentum: swing.momentum + dt * force,
        };
        let half = dt / T::new(2.);
        let middle = Turn {
            angle: shaft.angle + half * shaft.speed,
            ..shaft
        };
        moved(change(middle, moved(change(shaft, swing), half)), dt)
    }
}
