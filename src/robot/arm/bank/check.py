"""Clearance screens for the assembled prints and their installation."""

import math
from itertools import combinations

import numpy as np

from robot.arm import clearance, mesh, parts
from robot.arm.bank.cartridge import cartridge
from robot.arm.bank.frame import taper
from robot.arm.bank.layout import Layout
from robot.arm.spec import SpecError


def passage(arm, diameter=0.034, *, model=None):
    """A coaxial plug is invariant under roll, so one test covers every angle."""
    from manifold3d import Manifold

    if not arm.hollow:
        raise SpecError("the bank requires the through-tube joint")
    model = model or arm.bank_model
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


def installation(l: Layout, *, pack=None):
    arm = l.arm
    pack = pack or clearance.RearPack.from_layout(l)
    gaps = clearance.sweep(arm, pack=pack)
    fold = clearance.folded_gaps(arm, pack=pack)
    balance = clearance.roll_balance_gaps(arm, 0.5, pack=pack)

    return {
        "fork axial": gaps["bank to fork axial"],
        "rods": gaps["rod to bank"],
        "upper arm": gaps["bank to upper arm"],
        "bridge": gaps["bank to bridge"],
        "folded frame": min(v for k, v in fold.items() if "bank" in k),
        "balance": min(v for k, v in balance.items() if "bank" in k),
    }


def access(l, fixed):
    """Straight tool entry off the arm, using swept envelopes for moving parts."""
    from robot.arm.bank import fit

    depth = l.bank.length * 1000
    x, y, z = l.point(l.u, l.v, l.tie_seats[1])
    socket = fit.pin(x, y, z, l.bank.mount.nut_tool * 500, depth)
    bounds = {key: l.place(shape) for key, shape in fit.limits(l).items()}
    gap = min(
        socket.min_gap(shape.rotate((0, 0, i * l.step)), depth)
        for i in range(l.bank.count)
        for name, shape in bounds.items()
        if i or name != "rail cap"
    )
    # Allow a straight hex driver as wide as each head. Check with the PCB
    # present, including adjacent stations and the external clamp band.
    station = list(cartridge(l, l.stroke, 0))
    tools = [
        p for p in station if p.name in {"Foot_A", "Foot_B", "Rail_tie", "PCB_bolt"}
    ]
    obstacles = [(p, 0, p.solid) for p in fixed]
    obstacles.extend(
        (p, i, p.solid.rotate((0, 0, i * l.step)))
        for i in range(l.bank.count)
        for p in station
    )
    for p in tools:
        xmin, ymin, z, xmax, ymax, _ = p.solid.bounding_box()
        tool = fit.pin(
            (xmin + xmax) / 2, (ymin + ymax) / 2, z - depth, (xmax - xmin) / 2, depth
        )
        for other, i, solid in obstacles:
            if i or other is not p:
                gap = min(gap, tool.min_gap(solid, gap))
    if gap < 0.1:
        raise SpecError("fastener access blocked at the plate or rail locknut")
    return gap


def check_solids(l, fixed):
    # Winder is a root and two lips. Groove/flank contact is a separate fleet
    # check. Ignore coincident mating faces, but never a finite interference.
    intercept, slope = taper(l)

    def check_envelope(body):
        points = body.solid.to_mesh().vert_properties[:, :3]
        radius = np.linalg.norm(points[:, :2], axis=1)
        if (
            np.any(
                radius
                > np.minimum(l.envelope_radius, intercept + slope * points[:, 2]) + 1e-4
            )
            or points[:, 2].max() > l.front_limit + l.bank.length * 1000 + 1e-5
            or (l.parallel and points[:, 2].min() < l.front_limit - 1e-5)
        ):
            raise SpecError(f"{body.name} exceeds the tapered bank envelope")

    for body in fixed:
        check_envelope(body)
    if l.parallel:
        from robot.arm.bank.fit import limits

        sweep = l.place(limits(l)["stalk"])
        hall = next(p for p in cartridge(l, 0, 0) if p.name == "Hall")
        for obstacle in [*fixed, hall]:
            if sweep.min_gap(obstacle.solid, 1) < l.bank.guide_gap * 1000 - 1e-5:
                raise SpecError(f"moving tongue fouls {obstacle.name}")
    for position in (0, 0.5, 1):
        for wrap in (0, 1):
            station = list(cartridge(l, position * l.stroke, wrap * l.turns))
            for part in station:
                check_envelope(part)
            for a, b in combinations([*station, *fixed], 2):
                if a.solid.min_gap(b.solid, 0.01) < 0.001:
                    volume = (a.solid ^ b.solid).volume()
                    if volume > 0.001:
                        raise SpecError(
                            f"{a.name} / {b.name}: {volume:.2f} mm³ interference at stroke {position}, payout {wrap}"
                        )


def check_groove(l):
    """Takeoff samples include the extremes of the winding independent of stroke."""
    from robot.arm.bank.detail import detailed

    for phase in (0, 0.5, 1):
        turns = phase * l.turns
        for travel in (0, l.stroke):
            solids = detailed(l, travel, turns, list(cartridge(l, travel, turns)))
            for part in ("Idler", "Winder", "Fork"):
                if (solids[part] ^ solids["Tendon"]).volume() > 0.001:
                    raise SpecError(
                        f"Line clips {part} at {travel:g} mm, {turns:.2f} turns"
                    )


def removal(l, fixed):
    """Check post and chip clearance in the service direction for each layout."""
    from manifold3d import Manifold as M

    from robot.arm.bank.fit import BOARD, pin

    if l.parallel:
        # Sweep the tip past the board in the service direction. Include
        # every corner, even when the magnet is completely below the board.
        from robot.arm.bank.fit import box

        bottom = l.magnet(l.stroke) - l.bank.magnet[1] * 500
        corner, size = l.tongue(bottom, -l.station)
        sweep = l.place(box(*corner, *size))
        chip = next(p.solid for p in cartridge(l, 0, 0) if p.name == "Hall")
        board = next(p.solid for p in fixed if p.name == "Board")
        gap = min(
            sweep.min_gap(board, 5),
            *(
                sweep.min_gap(chip.rotate((0, 0, i * l.step)), 5)
                for i in range(l.bank.count)
            ),
        )
        if gap < 0.1:
            raise SpecError(f"PCB removal blocked at underside ({gap:.2f} mm)")
        return gap

    z = l.bank.pcb * 1000
    radius = 5
    bottom = l.along(l.stalk, z - BOARD / 2 - radius * l.s)
    top = l.magnet(0) + l.bank.magnet[1] * 500
    tip = l.place(pin(l.stalk, l.v, bottom, radius, top - bottom))
    sweep = M.batch_hull([tip, tip.translate((0, 0, z - l.bank.length * 1000))])
    chip = next(p.solid for p in cartridge(l, 0, 0) if p.name == "Hall")
    gap = min(
        sweep.min_gap(fixed[2].solid, 5),
        *(
            sweep.min_gap(chip.rotate((0, 0, i * l.step)), 5)
            for i in range(l.bank.count)
        ),
    )
    if gap < 0.1:
        raise SpecError(f"PCB removal blocked at relaxed magnet stalk ({gap:.2f} mm)")
    return gap
