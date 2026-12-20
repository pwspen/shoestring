"""Clearance screens for the assembled prints and their installation."""

import math

from robot.arm import clearance, mesh, parts
from robot.arm.bank.layout import Layout
from robot.arm.spec import SpecError


def passage(arm, diameter=None):
    """A coaxial plug is invariant under roll, so one test covers every angle."""
    from manifold3d import Manifold

    if not arm.hollow:
        raise SpecError("the bank requires the through-tube joint")
    model = arm.bank_model
    if diameter is None:
        diameter = arm.bank.bore
    forearm = parts.primitives(parts.solids(arm, arm.links["forearm"]))
    tube = forearm[0]
    first = -model.layout.bank.setback
    last = arm.links["forearm"].length - arm.arm.bracket
    if not math.isclose(tube.at[0] - tube.size[2] / 2, first) or not math.isclose(
        tube.at[0] + tube.size[2] / 2, last
    ):
        raise SpecError("tube does not reach both ends of passage")
    # Circumscribe the true gauge. Include the outlet land through the
    # base and omit only the tendons that the empty bore is for.
    n = 96
    length = last - first
    plug = Manifold.cylinder(length, diameter / 2 / math.cos(math.pi / n), quality=n)
    path = plug.rotate((0, 90, 0)).translate((first, 0, 0))

    def check(name, shape, gauge):
        if (shape ^ gauge).volume() > 1e-12:
            raise SpecError(f"{name} obstructs Ø{diameter * 1000:g} mm passage")

    for part in forearm:
        check(part.name, mesh._solid(part), path)
    fork = arm.links["elbow_hub"]
    raised = path.translate(fork.end)
    for part in parts.solids(arm, fork):
        check(part.name, mesh._solid(part), raised)
    # A circular check is also independent of the station azimuth.
    bore = plug.translate((0, 0, -length + model.layout.plate_top / 1000))
    for _, part, _ in model.instances():
        if part.name != "Outlet":
            check(part.name, part.solid.scale(0.001), bore)
    return length


def installation(l: Layout, *, pack):
    arm = l.arm
    gaps = clearance.sweep(arm, pack=pack)
    fold = clearance.folded_gaps(arm, pack=pack)
    balance = clearance.roll_balance_gaps(arm, 0.5, pack=pack)

    if not arm.linkage_reference:
        return {k: v for k, v in gaps.items() if "bank" in k} | {
            "upper arm": gaps["bank to upper arm"],
            "folded frame": min(v for k, v in fold.items() if "bank" in k),
            "balance": min(v for k, v in balance.items() if "bank" in k),
        }
    return {
        "fork axial": gaps["bank to fork axial"],
        "rods": gaps["rod to bank"],
        "upper arm": gaps["bank to upper arm"],
        "bridge": gaps["bank to bridge"],
        "folded frame": min(v for k, v in fold.items() if "bank" in k),
        "balance": min(v for k, v in balance.items() if "bank" in k),
    }
