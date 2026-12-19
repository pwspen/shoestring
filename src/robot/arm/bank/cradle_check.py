"""Assembly paths for one servo station repeated around the plate."""

from manifold3d import Manifold

from robot.arm.bank.idler_check import clear
from robot.arm.spec import SpecError


def access(m):
    c = m.cradle
    parts = {p.name: p.solid for p in m.stations[0]}
    holder = parts["Saddle"]
    # Slide each nut in before mounting the holder. Sweep a solid hexagon
    # (its centre hole fills in during translation) and try turning it.
    for i, x in enumerate(c.centers):
        nut = parts[f"Clamp_nut_{i}"]
        offset = (c.pad * 2 * (1 if i else -1), 0, 0)
        clear(
            holder, Manifold.batch_hull([nut, nut.translate(offset)]), "nut insertion"
        )
        turned = nut.translate((-x, -c.y, 0)).rotate((0, 0, 30)).translate((x, c.y, 0))
        if (holder ^ turned).volume() < 0.01:
            raise SpecError("clamp nut spins in slot")
    # Install each case before its clamp and drum. Allow the full plug to
    # approach from the rear with neighbours in place.
    case, plug = parts["STS3215"], parts["Connector"]
    entry = Manifold.batch_hull([case, case.translate((0, 0, c.top))])
    cable = Manifold.batch_hull([plug, plug.translate((0, -m.pack.radius * 1000, 0))])
    tools = list(c.tools())
    for station, p, angle in m.instances():
        if p.name in {"Tendon", "Outlet", "Wrap", "Hall", "Board", "PCB_bolt"}:
            continue
        solid = p.solid.rotate((0, 0, angle))
        if station != 1 or p.name not in {
            "STS3215",
            "Servo_clamp",
            "Spindle",
            "Connector",
            "Winder",
            "Clamp_bolt_0",
            "Clamp_bolt_1",
        }:
            clear(solid, entry, "servo insertion / " + p.name)
        if station != 1 or p.name != "Connector":
            clear(solid, cable, "plug insertion / " + p.name)
        for tool in tools:
            if (
                station == 1
                and tool.name == "Nut_socket"
                and p.name in {"Anchor_nut", "Anchor_bolt"}
            ):
                continue
            clear(solid, tool.solid, tool.name + " / " + p.name)


def script(m):
    """Single station on the plate with the tool envelopes in purple."""
    pieces = [*m.fixed, *m.stations[0], *m.cradle.tools()]
    commands = [step for p in pieces for step in p.steps]
    for p in pieces:
        commands.append(
            {
                "command": "appearance.assign",
                "params": {"bodies": [p.name], "color": p.color},
            }
        )
    commands.append({"command": "view.fit", "params": {}})
    return {"commands": commands}
