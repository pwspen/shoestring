"""Clearance screens for the assembled prints and their installation."""

from itertools import combinations

from robot.arm import clearance
from robot.arm.bank.cartridge import cartridge
from robot.arm.bank.fit import radial
from robot.arm.bank.layout import Layout
from robot.arm.spec import SpecError


def installation(l: Layout):
    arm, b = l.arm, l.bank
    pack = clearance.RearPack(b.setback, b.length, l.retainer_radius / 1000)
    gaps = clearance.sweep(arm, pack=pack)
    fold = clearance.folded_gaps(arm, pack=pack)
    balance = clearance.roll_balance_gaps(arm, 0.5, pack=pack)

    return {
        "fork axial": gaps["bank to fork axial"],
        "flange axial": gaps["bank to fork axial"] - b.flange * 1000,
        "rods": gaps["rod to bank"],
        "upper arm": gaps["bank to upper arm"],
        "bridge": gaps["bank to bridge"],
        "folded frame": min(v for k, v in fold.items() if "bank" in k),
        "balance": min(v for k, v in balance.items() if "bank" in k),
    }


def check_solids(l, fixed):
    # Winder is a root and two lips. Groove/flank contact is a separate fleet
    # check. Ignore coincident mating faces, but never a finite interference.
    for body in fixed:
        if (
            radial(body.solid) > l.retainer_radius + 1e-4
            or body.solid.bounding_box()[5] > l.bank.length * 1000
        ):
            raise SpecError(f"{body.name} exceeds the bank envelope")
    for position in (0, 0.5, 1):
        for wrap in (0, 1):
            station = list(cartridge(l, position * l.stroke, wrap * l.turns))
            for part in station:
                if (
                    radial(part.solid) > l.retainer_radius + 1e-4
                    or part.solid.bounding_box()[5] > l.bank.length * 1000
                ):
                    raise SpecError(f"{part.name} outside retainer envelope")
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
    """Sweep the relaxed tip back through the stationary board in relative motion."""
    from manifold3d import Manifold as M

    from robot.arm.bank.fit import BOARD, pin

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
