"""SolidCraft inspection sheet. Left is a radial section, right the PCB underside."""

from dataclasses import replace

from robot.arm.bank import base


def section(m):
    travel = m.guide.alignment * 1000
    parts = {p.name: p for p in m.station(m.layout, travel, 0)}
    # Cropping uses copies. Keep the whole Hall over the exposed land.
    board = m.ring.board
    cropped = replace(board, steps=board.steps.copy())
    cropped.box((-50, -50, 0), (50, 100, 100), "far half", cut=True)
    cropped.box((-1, -50, 0), (60, 36, 100), "lower edge", cut=True)
    cropped.box((-1, 14, 0), (60, 36, 100), "upper edge", cut=True)
    for part in (
        cropped,
        *(
            parts[name]
            for name in ("Saddle", "Plunger", "Spring", "Cross_pin", "Magnet", "Axle")
        ),
    ):
        part.box((m.x, -50, -1), (90, 100, 140), "guide section", cut=True)
        yield part
    yield parts["Hall"]


def underside(m):
    # Same hole positions, viewed looking at the soldered sensors.
    board = m.ring.board
    yield base.blank(replace(m.ring.outline, name="Annulus"), board.color, m.ring.base)
    for i in range(6):
        chip = m.ring.chip(f"Sensor {i + 1}")
        if i:
            chip.index(i * m.layout.step)
        yield chip


def script(m):
    commands = []
    for parts, rotation, delta, name in (
        (section(m), 0, [-m.x, -42, 0], "Section at sensing plane"),
        (underside(m), -90, [m.ring.base, 20, m.ring.die_z], "Sensor side"),
    ):
        names = []
        for part in parts:
            names.append(part.name)
            commands.extend(part.steps)
            commands.append(
                {
                    "command": "appearance.assign",
                    "params": {"bodies": [part.name], "color": part.color},
                }
            )
        commands.append(
            {
                "command": "solid.move",
                "params": {
                    "name": name,
                    "bodies": names,
                    "angle": rotation,
                    "axis": [0, 1, 0],
                    "translate": delta,
                },
            }
        )
    commands.append(
        {
            "command": "view.apply",
            "params": {
                "camera": {
                    "target": [0, 0, m.ring.die_z],
                    "yaw": -1.57,
                    "pitch": 0.015,
                    "distance": 207,
                    "fov": 0,
                }
            },
        }
    )
    commands.append({"command": "view.fit", "params": {}})
    return {"commands": commands}
