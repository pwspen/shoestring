"""Gripper profiles in the hinge plane, shared by CAD and Newton."""

from dataclasses import replace

from robot.arm.sheet import Hole, Placed, Sheet
from robot.arm.solid import Solid, with_mass
from robot.arm.spec import Arm


def _profile(
    name: str, placed: Placed, material: str, *, printed: bool = False
) -> Solid:
    return Solid(
        name,
        "box",
        placed.size,
        placed.centre,
        "z",
        material,
        placed.sheet.density,
        placed,
        printed=printed,
    )


def finger(arm: Arm) -> Solid:
    """One finger. Its local origin is the pin, the inside face at -offset."""
    c = arm.claw
    tip = arm.claw_tip[0]
    start, height = c.shoulder
    # Lay out the gripping edge along y=0 before placing it on the pin.
    pitch = (tip - start) / c.teeth
    edge = [(start, 0.0)]
    for i in range(c.teeth):
        x = start + (i + 0.5) * pitch
        edge.extend([(x - c.groove, 0), (x, c.groove), (x + c.groove, 0)])

    # Intersect the sloping sides of each window with the outside rail.
    taper = (height - c.nose) / (tip - start)

    def outer(x: float) -> tuple[float, float]:
        gap = (height - 2 * c.rail - taper * (x - start)) / (1 + taper * c.slope)
        return x + c.slope * gap, c.rail + gap

    blank = Sheet("finger", "", c.width, arm.materials["finger"].density)
    windows = []
    spacing = (tip - start - c.rail) / c.windows
    for i in range(c.windows):
        x = start + i * spacing
        end = x + spacing - c.rib
        outline = ((x, c.rail), (end, c.rail), outer(end), outer(x))
        windows.append(replace(blank, outline=outline, corners=c.fillet))

    pin = (0.0, c.offset)
    outline = (
        *edge,
        (tip, 0),
        (tip, c.nose),
        (start, height),
        (0, c.offset + c.pivot),
        (-c.pivot, c.offset),
        (0, c.offset - c.pivot),
    )
    profile = replace(
        blank,
        outline=outline,
        arc_centres=(None,) * (len(outline) - 3) + (pin, pin, None),
        holes=(Hole(pin, 2 * c.pin),),
        windows=tuple(windows),
    )
    placed = Placed(profile, "XY", -c.width / 2, (0, -c.offset))
    return with_mass(_profile("finger", placed, "finger", printed=True), c.finger_mass)


def opposite(finger: Solid) -> Solid:
    """Turn the very same profile over for the other side."""
    assert finger.sheet
    x, y = finger.sheet.origin
    placed = replace(finger.sheet, mirror_v=True, origin=(x, -y))
    return replace(finger, sheet=placed, at=placed.centre)


def hand(arm: Arm) -> list[Solid]:
    c = arm.claw
    length, _, height = c.housing
    shoulder = c.housing_start + length
    palm = arm.links["hand"].length
    half = c.offset + c.pivot
    end = palm + c.pivot
    pins = [arm.claw_hinge(side) for side in (-1, 1)]
    cheek = Sheet(
        "cheek",
        "",
        c.cheek,
        arm.materials["motor"].density,
        outline=((shoulder, -half), (end, -half), (end, half), (shoulder, half)),
        corners=(0, c.pivot, c.pivot, 0),
        holes=tuple(Hole((x, y), 2 * c.pin) for x, y, _ in pins),
    )
    solids = [
        Solid(
            "housing",
            "box",
            c.housing,
            (c.housing_start + length / 2, 0, 0),
            "z",
            "motor",
            1.0,
        )
    ]
    for i, at in enumerate(pins):
        solids.append(
            Solid(
                f"pin{i}",
                "cylinder",
                (c.pin, height + c.cheek, 0),
                at,
                "z",
                "aluminium",
                1.0,
            )
        )
    for i, z in enumerate((-height / 2, height / 2 - c.cheek)):
        solids.append(_profile(f"cheek{i}", Placed(cheek, "XY", z), "motor"))
    # The palm's estimate includes the unmodelled drive. Distribute it
    # over the same volumes in both targets.
    density = c.hand_mass / sum(s.volume for s in solids)
    return [replace(s, density=density) for s in solids]
