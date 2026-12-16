"""Clearance screens for the assembled prints and their installation."""

from itertools import combinations

import numpy as np

from robot.arm import clearance
from robot.arm.bank.cartridge import cartridge
from robot.arm.bank.frame import taper
from robot.arm.bank.layout import Layout
from robot.arm.spec import SpecError


def installation(l: Layout):
    arm = l.arm
    pack = clearance.RearPack.from_layout(l)
    gaps = clearance.sweep(arm, pack=pack)
    fold = clearance.folded_gaps(arm, pack=pack)
    balance = clearance.roll_balance_gaps(arm, 0.5, pack=pack)

    return {
        "fork axial": gaps["bank to fork axial"],
        "flange axial": gaps["bank to fork axial"]
        - l.front_limit
        - l.bank.flange * 1000,
        "rods": gaps["rod to bank"],
        "upper arm": gaps["bank to upper arm"],
        "bridge": gaps["bank to bridge"],
        "folded frame": min(v for k, v in fold.items() if "bank" in k),
        "balance": min(v for k, v in balance.items() if "bank" in k),
    }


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
            or (
                l.parallel
                and body.name != "Roll_flange"
                and not body.name.startswith("Hub_bolt")
                and points[:, 2].min() < l.front_limit - 1e-5
            )
        ):
            raise SpecError(f"{body.name} exceeds the tapered bank envelope")

    for body in fixed:
        check_envelope(body)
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
        # Off the arm, pull the annular board over the flange towards -Z.
        # Sweep the exposed post through the clearance window even at full load.
        bottom = l.magnet(l.stroke) - l.bank.magnet[1] * 500
        sweep = l.place(pin(l.stalk, l.v, bottom, 5, -l.station - bottom))
        chip = next(p.solid for p in cartridge(l, 0, 0) if p.name == "Hall")
        board = fixed[2].solid
        flange = next((p.solid for p in fixed if p.name == "Roll_flange"), None)
        gap = min(
            sweep.min_gap(board, 5),
            *(
                sweep.min_gap(chip.rotate((0, 0, i * l.step)), 5)
                for i in range(l.bank.count)
            ),
        )
        if flange is not None:
            gap = min(gap, flange.min_gap(board, 5), flange.min_gap(chip, 5))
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
