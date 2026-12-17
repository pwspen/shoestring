"""Mid-stroke component masses for the rolling forearm and fit report."""

from dataclasses import dataclass

import numpy as np

from robot.arm import catalog, parts, stops
from robot.arm.bank.export import instance_name, mesh
from robot.arm.bank.mount import TILT
from robot.arm.solid import BankPart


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


def components(model, *, printed=(), omitted=(), spring=None):
    l = model.layout
    b = l.bank
    materials = l.arm.materials
    alu = materials["aluminium"].density
    plastic = materials["petg"].density * b.print_fraction
    known = {
        "STS3215": l.servo.mass,
        "Bearing": catalog.load().bearings["625"].mass,
        "Spring": (spring or l.spring).mass,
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
            Guide_frame=plastic,
            Tube_clamp=plastic,
        )
    density.update(dict.fromkeys(printed, plastic))
    result = []
    for station, part, angle in model.instances():
        prefix = f"Bank {station}" if station else "Bank"
        if part.name in omitted or part.name in {"Hall", "Outlet", "Tendon", "Spindle"}:
            continue
        solid = part.solid.rotate((0, 0, angle)).rotate((0, TILT, 0)).scale(0.001)
        body = mesh(solid)
        m = known.get(
            part.name,
            body.volume * density.get(part.name, materials["steel"].density),
        )
        center = body.center_mass - (b.setback, 0, 0)
        tensor = body.moment_inertia * (m / body.volume)
        result.append(
            BankPart(
                f"{prefix} {part.name}",
                float(m),
                tuple(center.tolist()),
                tuple(map(tuple, tensor.tolist())),
                "motor" if part.name == "STS3215" else "bank",
                instance_name(part.name, station),
            )
        )
    if b.extras:
        # Wiring and unallocated hardware follow the modeled distribution.
        mass, center, tensor = parts.mass_properties(result)
        result.append(
            BankPart(
                "Bank wiring and hardware allowance",
                b.extras,
                center,
                tuple(map(tuple, (np.array(tensor) * (b.extras / mass)).tolist())),
                "bank",
            )
        )
    return tuple(result)


def estimate(model):
    mass, center, tensor = parts.mass_properties(model.components)
    return Estimate(mass, np.array(center), np.array(tensor))


def report(model):
    result = estimate(model)
    lines = [
        "## Estimated added inertia at mid stroke",
        "",
        f"Mounted bank {result.mass:.3f} kg. COM {-1000 * result.center[0]:.1f} mm aft of the elbow.",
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
