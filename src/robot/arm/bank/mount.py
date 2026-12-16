"""Place the standalone mid-stroke bank rigidly in the rolling forearm frame."""

from functools import cached_property

from manifold3d import Manifold, OpType

from robot.arm import mesh
from robot.arm.bank import fit, frame
from robot.arm.bank.cartridge import cartridge
from robot.arm.spec import Arm

# The nose is at local Z=0. Positive bank Z goes back along forearm -X.
TILT = -90


class BankModel:
    def __init__(self, arm: Arm):
        self.fit = fit.solve(arm)
        self.layout = self.fit[0].layout

    @cached_property
    def fixed(self):
        return frame.frame(self.layout)

    @cached_property
    def stations(self):
        l = self.layout
        return [
            list(cartridge(m, m.stroke / 2, m.turns / 2))
            for m in (l.channel(i) for i in range(l.bank.count))
        ]

    @cached_property
    def volume_mm3(self):
        return sum(
            p.solid.volume() for group in [self.fixed, *self.stations] for p in group
        )

    def cad(self, origin_mm):
        from robot.arm.bank.export import stack

        steps, colors = stack(self.fixed, self.layout, self.stations[0])
        names = [name for group in colors.values() for name in group]
        x, y, z = origin_mm
        steps.append(
            {
                "command": "solid.move",
                "params": {
                    "name": "Rear tendon bank",
                    "bodies": names,
                    "axis": [0, 1, 0],
                    "angle": TILT,
                    "translate": [x - self.layout.bank.setback * 1000, y, z],
                },
            }
        )
        steps.append(
            {
                "command": "browser.visibility",
                "params": {"items": ["Cover"], "visible": False},
            }
        )
        return steps, names

    @cached_property
    def visuals(self):
        """Open view, one Newton visual per colour, in forearm metres."""
        l = self.layout
        groups = {}
        for p in self.fixed:
            if p.name != "Cover":
                groups.setdefault(p.color, []).append(p.solid)
        for i, station in enumerate(self.stations):
            for p in station:
                groups.setdefault(p.color, []).append(
                    p.solid.rotate((0, 0, i * l.step))
                )
        surfaces = []
        for color, shapes in groups.items():
            shape = Manifold.batch_boolean(shapes, OpType.Add)
            mounted = (
                shape.rotate((0, TILT, 0))
                .scale(0.001)
                .translate((-l.bank.setback, 0, 0))
            )
            surfaces.append(mesh.colored_surface("bank/" + color[1:], color, mounted))
        return surfaces
