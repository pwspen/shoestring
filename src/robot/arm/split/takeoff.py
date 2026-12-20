"""Open synchronous belt carrying absolute forearm rotation back to the lift axis."""

import math

from robot.arm import catalog, hubs
from robot.arm.sheet import Hole, Placed, Sheet
from robot.arm.solid import Solid, with_mass


def solids(arm, name):
    c = arm.split.counterweight
    length = arm.links["upper_arm"].length
    if name not in ("upper_arm", "elbow_hub"):
        return
    layout = hubs.layout(arm)
    stock = catalog.load()
    t = stock.sheets[c.flange].thickness

    def ring(key, x, y, r, bore, w, material="aluminium"):
        return Solid(
            key,
            "tube",
            (r, bore, w),
            (x, y, 0),
            "y",
            material,
            arm.materials[material].density,
        )

    if name == "upper_arm":
        for sign in (-1, 1):
            run = Solid(
                f"reference_belt{sign}",
                "box",
                (length, c.width, c.rim),
                (length / 2, c.lane, sign * c.radius),
                "x",
                "belt",
                arm.materials["belt"].density,
            )
            # Allocate the two half wraps to the straight runs.
            yield with_mass(run, run.mass * (1 + math.pi * c.radius / length))
        # Concentric follower inertia approximated on the upper arm.
        start = layout.shoulder.head_face
        end = c.lane + c.width / 2 + t
        yield ring(
            "reference_journal", 0, (start + end) / 2, c.journal, c.bore, end - start
        )
        yield ring(
            "reference_follower",
            0,
            c.lane,
            c.radius - c.rim / 2,
            c.journal,
            c.width,
            "acetal",
        )
        phase = math.radians(c.phase)
        eye = Hole(
            (c.elbow_eye * math.cos(phase), c.elbow_eye * math.sin(phase)),
            stock.bolts["m3"].clearance,
        )
        plate = Sheet(
            "reference_flange",
            c.flange,
            t,
            arm.materials["aluminium"].density,
            disc=2 * (c.elbow_eye + arm.arm.edge),
            holes=(Hole((0, 0), 2 * c.journal), eye),
        )
        yield hubs._sheet(plate.name, Placed(plate, "XZ", end - t), plate.density)
    if name == "elbow_hub":
        yield ring(
            "reference_driver",
            0,
            c.lane,
            c.radius - c.rim / 2,
            c.journal,
            c.width,
            "acetal",
        )
        # Stand off from the outside face of the fork plate.
        span = c.lane - c.width / 2 - layout.fork_inner - layout.t
        yield ring(
            "reference_adapter",
            0,
            c.lane - (c.width + span) / 2,
            c.journal + c.rim / 2,
            c.bore,
            span,
        )
