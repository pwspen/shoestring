"""What the installed hardware should add to the LADRC disturbance estimate.

The firmware calls every acceleration its current does not explain a
disturbance. The hardware model predicts the parts of it from measured motion.
"""

import math

from robot import protocol
from robot.dashboard import hardware

TRACKING = (1, 2, 5, 6)  # unit: modes with the LADRC observer, retired ones too
POLES = 3  # unit: equal observer poles, each a first order lag


class Disturbance:
    """Accelerations at the output shaft in rad/s², positive with rotation."""

    def __init__(self, setup, settings):
        v = setup["values"]
        p = hardware.dynamics(setup)
        a, self.g = p["inertia"], p["gravity_nm"]
        self.b, self.d, self.h = (
            p[k] for k in ("coupling", "upper_inertia", "upper_gravity")
        )
        self.linked = setup["kind"] == hardware.PENDULUM
        # The controller's inertia: the upper link hangs free and in line.
        self.coupled = self.b**2 / self.d if self.linked else 0.0
        self.inertia = a - self.coupled
        self.drag, self.edge = v["drag_nm"], v["transition_rad_s"]
        self.viscous, self.low = p["viscous"], p["low_speed_nm"]
        self.hinge = v.get("hinge_damping_nm_s", 0.0)
        assumed = settings["b0"] / protocol.scale("b0")
        self.excess = v["nm_a"] / self.inertia - assumed
        # Equal once b0 comes from this hardware, apart from wire rounding.
        if math.isclose(self.excess + assumed, assumed, rel_tol=0.01):
            self.excess = 0.0
        self.bias = p["bias_nm"]
        self.rate = math.tau * settings["observer"]
        names = ["friction"]
        if self.g:
            names.insert(0, "gravity")
        if self.linked:
            names.insert(1, "link")
        if self.excess or self.bias:
            names.append("motor")
        self.stages = {name: [0.0] * POLES for name in names}

    def step(self, shaft, speed, accel, link, link_rate, amps, dt):
        """Pass the torques of this instant through the observer's lag."""
        torque = {
            "gravity": -self.g * math.sin(shaft),
            "friction": -self.friction(speed),
            # The fits count a positive bias as load on the motor.
            "motor": self.excess * self.inertia * amps - self.bias,
        }
        if self.linked:
            torque["link"] = -self.reaction(shaft, speed, accel, link, link_rate)
        keep = math.exp(-self.rate * dt)
        for name, lag in self.stages.items():
            value = torque[name] / self.inertia
            for i in range(POLES):
                value = lag[i] = value + keep * (lag[i] - value)

    def friction(self, speed):
        """fit_models.friction for one speed. Runs every simulated millisecond."""
        level = self.drag
        if self.low:
            level += self.low * math.exp(-((speed / hardware.KNEE) ** 2))
        return level * math.tanh(speed / self.edge) + self.viscous * speed

    def reaction(self, shaft, speed, accel, link, link_rate):
        """Hinge torque beyond the inertia already in the controller's gain."""
        bend = shaft - link
        slip = self.hinge * (speed - link_rate)
        drive = self.b * math.sin(bend) * speed**2 - self.h * math.sin(link) + slip
        return (
            self.b / self.d * math.cos(bend) * drive
            + self.b * math.sin(bend) * link_rate**2
            + self.coupled * math.sin(bend) ** 2 * accel
            + slip
        )

    def parts(self):
        """In mrad/s², like the firmware's disturbance_mrad_s2."""
        return {name: round(lag[-1] * 1000) for name, lag in self.stages.items()}


def split(setup, settings):
    """None where the firmware estimates no disturbance to split."""
    if (
        not setup
        or settings.get("mode") not in TRACKING
        or settings.get("experiment") is not None
        or not settings.get("b0")
        or not settings.get("observer")
    ):
        return None
    return Disturbance(setup, settings)
