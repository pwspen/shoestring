"""Read-only parameter EKF for repeated motion, with one state per enable."""

import math
from collections import deque

import numpy as np

from robot.dashboard.motor_policy import TICKS_S


class GainFilter:
    """Predict measured mA from acceleration, drag, gravity and bias.

    The first state is log(output acceleration per amp). Use disjoint
    windows to avoid counting the same current samples repeatedly.
    """

    def __init__(self, settings, refresh_ms):
        self.x = np.zeros(6)
        self.x[0] = math.log(settings["b0"] / 100)
        self.p = np.diag([1.0, 100**2, 200**2, 500**2, 500**2, 500**2])
        self.prior = self.x.copy()
        self.precision = np.diag(1 / self.p.diagonal())
        # Only recordings of the old Oscillate mode name their two periods.
        self.single = settings.get("profile") == "sine" and settings[
            "second_period"
        ] in (0, settings["period"])
        self.interval = refresh_ms * TICKS_S // 1000
        self.origin = None
        self.points = []
        self.loads = deque(maxlen=400)
        self.directions = [0, 0]
        self.errors = 0.0
        self.noise = 9.0  # mA squared, floor for averaged current and model error
        self.information = np.zeros((6, 6))
        self.rhs = np.zeros(6)

    def correct(self, row):
        # Iterated EKF in information form. Keep sufficient statistics in
        # physical units so earlier readings can be relinearized cheaply
        # when the inferred gain moves far from the initial setting.
        u = np.array(row[:6], dtype=float)
        self.information *= 0.999
        self.rhs *= 0.999
        a = 1000 * math.exp(-self.x[0])
        jacobian = u.copy()
        jacobian[0] *= -a
        error = row[6] - a * u[0] - u[1:] @ self.x[1:]
        variance = jacobian @ self.p @ jacobian + self.noise
        self.errors = 0.95 * self.errors + 0.05 * min(25, error**2 / variance)
        weight = 1 / self.noise
        self.noise = max(9.0, 0.95 * self.noise + 0.05 * min(error**2, 9 * variance))
        if error**2 > 25 * variance:
            return
        self.directions[int(u[1] > 0)] += 1
        self.information += weight * np.outer(u, u)
        self.rhs += weight * u * row[6]
        for _ in range(5):
            physical = self.x.copy()
            physical[0] = 1000 * math.exp(-self.x[0])
            derivative = np.ones(6)
            derivative[0] = -physical[0]
            score = derivative * (self.rhs - self.information @ physical)
            score += self.precision @ (self.prior - self.x)
            self.p = np.linalg.inv(
                self.precision + self.information * np.outer(derivative, derivative)
            )
            step = self.p @ score
            self.x += step
            self.x[0] = np.clip(self.x[0], math.log(0.01), math.log(10000))
            if abs(step[0]) < 1e-5:
                break

    def record(self, sample):
        if self.origin is None:
            self.origin = sample.tick
        elapsed = (sample.tick - self.origin) % 2**32

        gain = math.exp(self.x[0])
        width = 1.96 * math.sqrt(max(0, self.p[0, 0]))
        self.loads.append([elapsed / TICKS_S, sample.disturbance_mrad_s2 / 1000])
        self.latest = [
            elapsed / TICKS_S,
            gain,
            gain * math.exp(-width),
            gain * math.exp(width),
        ]
        if self.points and elapsed - self.points[-1][0] * TICKS_S < self.interval - 0.1:
            return
        self.points.append(self.latest)
        if len(self.points) > 400:
            self.points = self.points[::2]
            self.interval *= 2

    def snapshot(self):
        # Project acceleration onto the nuisance regressors. A large number
        # of repetitions of the same arc need not identify inertia.
        f = self.information
        independent = f[0, 0] - f[0, 1:] @ np.linalg.pinv(f[1:, 1:]) @ f[1:, 0]
        if min(self.directions) < 5:
            note = "Need more clean motion in both directions."
        elif self.single or independent <= 0.01 * f[0, 0]:
            note = "Gravity and inertia may be confounded. Try two distinct periods."
        elif self.errors > 2:
            note = "Current disagrees with the model. Check load and contact."
        elif self.p[0, 0] > 0.04:
            note = "Inertia is still uncertain. Collect more varied motion."
        else:
            note = ""
        trace = self.points.copy()
        if trace and trace[-1] is not self.latest:
            trace.append(self.latest)
        return {
            "trace": trace,
            "loads": list(self.loads),
            "windows": sum(self.directions),
            "warning": note,
        }
