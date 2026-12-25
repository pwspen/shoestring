//! Python access to `physics.rs` in double precision. Only conversion and the
//! loops over arrays live here. Add no equation.
use numpy::{PyArray1, PyReadonlyArray1};
use pyo3::{exceptions::PyValueError, prelude::*};
use xdrive_control::physics::{self, Swing, Turn};

/// Longest step for following a free link. Swings then stay within 0.02 rad.
const STEP: f64 = 0.004; // unit: s

type Row<'py> = PyReadonlyArray1<'py, f64>;

#[pyclass(frozen)]
struct Drag(physics::Drag<f64>);

#[pymethods]
impl Drag {
    #[new]
    fn new(sliding: f64, low_speed: f64, transition: f64, viscous: f64) -> Self {
        Self(physics::Drag {
            sliding,
            low_speed,
            transition,
            viscous,
        })
    }

    /// Friction torque at one speed in rad/s.
    fn torque(&self, speed: f64) -> f64 {
        self.0.torque(speed)
    }

    /// Friction torque at each speed.
    fn torques<'py>(&self, py: Python<'py>, speed: Row<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_iter(py, speed.as_array().iter().map(|&v| self.0.torque(v)))
    }
}

#[pyclass(frozen)]
struct Load(physics::Load<f64>);

#[pymethods]
impl Load {
    #[new]
    #[pyo3(signature = (inertia, gravity, coupling=0., link_inertia=0., link_gravity=0., hinge=0.))]
    fn new(
        inertia: f64,
        gravity: f64,
        coupling: f64,
        link_inertia: f64,
        link_gravity: f64,
        hinge: f64,
    ) -> Self {
        Self(physics::Load {
            inertia,
            gravity,
            coupling,
            link_inertia,
            link_gravity,
            hinge,
        })
    }

    #[getter]
    fn linked(&self) -> bool {
        self.0.linked()
    }

    #[getter]
    fn relief(&self) -> f64 {
        self.0.relief()
    }

    #[getter]
    fn resting_inertia(&self) -> f64 {
        self.0.resting_inertia()
    }

    /// Torque that holds the shaft body against its weight.
    fn weight(&self, angle: f64) -> f64 {
        self.0.weight(angle)
    }

    /// Torque the shaft needs to carry along a link at this angle and rate.
    fn reaction(&self, angle: f64, speed: f64, accel: f64, link: f64, rate: f64) -> f64 {
        let (shaft, link) = (
            Turn { angle, speed },
            Turn {
                angle: link,
                speed: rate,
            },
        );
        self.0.reaction(shaft, accel, link)
    }

    /// Momentum of the free link about the hinge.
    fn momentum(&self, angle: f64, speed: f64, link: f64, rate: f64) -> f64 {
        let (shaft, link) = (
            Turn { angle, speed },
            Turn {
                angle: link,
                speed: rate,
            },
        );
        self.0.swinging(shaft, link).momentum
    }

    /// Rate of a link at this angle and momentum.
    fn rate(&self, angle: f64, speed: f64, link: f64, momentum: f64) -> f64 {
        let swing = Swing {
            angle: link,
            momentum,
        };
        self.0.link(Turn { angle, speed }, swing).speed
    }

    /// Link angle and momentum after `dt`, for a shaft that starts at this
    /// angle and turns at this mean speed.
    fn follow(&self, angle: f64, speed: f64, link: f64, momentum: f64, dt: f64) -> (f64, f64) {
        let swing = Swing {
            angle: link,
            momentum,
        };
        let next = self.0.follow(Turn { angle, speed }, swing, dt);
        (next.angle, next.momentum)
    }

    /// Motor torque after drag for a motion sampled every `dt` that starts
    /// with everything at rest and the free link hanging down.
    fn torques<'py>(
        &self,
        py: Python<'py>,
        angle: Row<'py>,
        speed: Row<'py>,
        accel: Row<'py>,
        dt: f64,
    ) -> PyResult<Bound<'py, PyArray1<f64>>> {
        let (angle, speed, accel) = (angle.as_array(), speed.as_array(), accel.as_array());
        if angle.len() != speed.len() || angle.len() != accel.len() {
            return Err(PyValueError::new_err("Expected equally long arrays"));
        }
        let steps = (dt / STEP).ceil().max(1.);
        let step = dt / steps;
        let mut swing = Swing {
            angle: 0.,
            momentum: 0.,
        };
        let rows = angle.iter().zip(speed).zip(accel);
        Ok(PyArray1::from_iter(
            py,
            rows.map(|((&angle, &speed), &accel)| {
                let shaft = Turn { angle, speed };
                let torque = self.0.torque(shaft, accel, self.0.link(shaft, swing));
                if self.0.linked() {
                    for i in 0..steps as usize {
                        // Mean angle and speed at a steady acceleration.
                        let start = i as f64 * step;
                        let shaft = Turn {
                            angle: angle + start * (speed + 0.5 * accel * start),
                            speed: speed + accel * (start + 0.5 * step),
                        };
                        swing = self.0.follow(shaft, swing, step);
                    }
                }
                torque
            }),
        ))
    }
}

#[pymodule]
mod robot_physics {
    #[pymodule_export]
    use super::{Drag, Load};

    #[pymodule_export]
    const KNEE: f64 = xdrive_control::physics::KNEE;
}
