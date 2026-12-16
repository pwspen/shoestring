"""Mid-stroke estimate for the fit report only. No change to Newton masses."""

from dataclasses import dataclass

import numpy as np

from robot.arm import catalog, stops
from robot.arm.bank.export import mesh
from robot.arm.bank.mount import TILT


@dataclass
class Estimate:
    mass: float
    center: np.ndarray  # metres, relative to elbow on the roll axis
    tensor: np.ndarray  # kg m² at COM, forearm axes

    def added(self, arm, lift, fold, below=False):
        """Pan, lift and relative elbow diagonals at zero roll, other joints held."""
        a, q = np.radians([lift, fold])
        angle = a - q
        x, y, z = self.center
        z += (-1 if below else 1) * arm.links["elbow_hub"].end[2]
        reach = arm.links["upper_arm"].length
        forward = reach * np.cos(a) + x * np.cos(angle) - z * np.sin(angle)
        up = reach * np.sin(a) + x * np.sin(angle) + z * np.cos(angle)
        vertical = np.array([np.sin(angle), 0, np.cos(angle)])
        return np.array(
            [
                vertical @ self.tensor @ vertical + self.mass * (forward**2 + y**2),
                self.tensor[1, 1] + self.mass * (forward**2 + up**2),
                self.tensor[1, 1] + self.mass * (x**2 + z**2),
            ]
        )


def estimate(model):
    l = model.layout
    b = l.bank
    materials = l.arm.materials
    alu = materials["aluminium"].density
    plastic = materials["petg"].density * b.print_fraction
    known = {
        "STS3215": l.servo.mass,
        "Bearing": catalog.load().bearings["625"].mass,
        "Spring": l.spring.mass,
    }
    density = {
        "Board": b.pcb_density,
        "Magnet": b.magnet_density,
        "Rail": alu,
        "Roll_flange": alu,
        **dict.fromkeys(
            ["Slide", "Keeper", "Winder", "Idler", "Nose", "Fork", "Retainer"], plastic
        ),
    }
    if l.parallel:
        density.update(
            Nose=alu,
            Alignment_ring=plastic,
            Post_guide=plastic,
            Spring_seat=alu,
            Rail_stop=alu,
            Board_spacer=plastic,
        )
    total = 0
    first = np.zeros(3)
    tensor = np.zeros((3, 3))

    def shift(r):
        return np.eye(3) * (r @ r) - np.outer(r, r)

    for i, group in [(0, model.fixed), *enumerate(model.stations)]:
        for part in group:
            if part.name in {"Cable_space", "Hall", "Outlet", "Tendon", "Spindle"}:
                continue
            solid = (
                part.solid.rotate((0, 0, l.step * i)).rotate((0, TILT, 0)).scale(0.001)
            )
            body = mesh(solid)
            m = known.get(
                part.name,
                body.volume * density.get(part.name, materials["steel"].density),
            )
            center = body.center_mass - (b.setback, 0, 0)
            total += m
            first += m * center
            tensor += m * (body.moment_inertia / body.volume + shift(center))
    center = first / total
    # Unallocated hardware follows the modeled mass distribution.
    mass = total + b.extras
    return Estimate(mass, center, mass * (tensor / total - shift(center)))


def report(model):
    result = estimate(model)
    lines = [
        "## Estimated added inertia at mid stroke",
        "",
        f"Bank with adapter {result.mass:.3f} kg. COM {-1000 * result.center[0]:.1f} mm aft of the elbow.",
        "Locked remaining joints, neutral roll. Below is a hypothetical translation and interferes on the default arm.",
        "",
        "| Lift / fold ° | Position | Pan kg·m² | Lift kg·m² | Elbow kg·m² |",
        "|---|---|---:|---:|---:|",
    ]
    minimum = stops.cushions(model.layout.arm)[2].commands[0]
    for lift, fold in ((minimum, minimum), (90, 90), (90, 150)):
        for below in (False, True):
            pan, shoulder, elbow = result.added(model.layout.arm, lift, fold, below)
            lines.append(
                f"| {lift} / {fold} | {'Below' if below else 'Above'} | {pan:.4f} | {shoulder:.4f} | {elbow:.4f} |"
            )
    return lines
