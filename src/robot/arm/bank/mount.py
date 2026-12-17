"""Place the mid-stroke actuator bank rigidly in the rolling forearm frame."""

from functools import cached_property

from manifold3d import Manifold, OpType

from robot.arm import mesh
from robot.arm.bank import fit, frame
from robot.arm.bank.cartridge import cartridge
from robot.arm.bank.flange import interface
from robot.arm.spec import Arm

# The nose is at local Z=0. Positive bank Z goes back along forearm -X.
TILT = -90


class BankModel:
    def __init__(self, arm: Arm):
        self.fit = fit.solve(arm)
        self.layout = self.fit[0].layout

    @cached_property
    def pack(self):
        from robot.arm.clearance import RearPack

        return RearPack.from_layout(self.layout)

    @property
    def clearance_diameter(self):
        return 2 * (self.pack.radius + self.layout.bank.radial_reserve)

    @cached_property
    def fixed(self):
        fixed = frame.frame(self.layout)
        if not self.layout.parallel:
            fixed.extend(interface(self.layout))
        return fixed

    @cached_property
    def stations(self):
        l = self.layout
        return [
            list(cartridge(m, m.stroke / 2, m.turns / 2))
            for m in (l.channel(i) for i in range(l.bank.count))
        ]

    def instances(self):
        """Station number, part and rotation about the module axis. Zero is fixed."""
        for part in self.fixed:
            yield 0, part, 0
        for index, station in enumerate(self.stations):
            for part in station:
                yield index + 1, part, index * self.layout.step

    @cached_property
    def components(self):
        from robot.arm.bank.inertia import components

        return components(self)

    @cached_property
    def volume_mm3(self):
        return sum(part.solid.volume() for _, part, _ in self.instances())

    def cad_materials(self):
        """Effective densities in g/cm³, spreading the allowance over physical parts."""
        from robot.arm.bank.export import instance_name

        masses = {s.cad_name: s.mass for s in self.components if s.cad_name}
        scale = 1 + self.layout.bank.extras / sum(masses.values())
        for station, part, _ in self.instances():
            name = instance_name(part.name, station)
            # SolidCraft requires positive density even for routing envelopes.
            density = (
                masses[name] * scale * 1e6 / part.solid.volume()
                if name in masses
                else 1e-9
            )
            density = round(density, 9)
            label = part.color
            if self.layout.parallel:
                label = {
                    "Nose": "laser-cut aluminium",
                    "Guide_frame": "printed PETG",
                    "Tube_clamp": "printed PETG",
                    "Rail": "stock aluminium tube",
                    "Spring_seat": "steel washer",
                    "Rail_stop": "steel washer",
                    "Rail_spacer": "steel spacer",
                    "Rail_nut": "steel locknut",
                }.get(part.name, label)
            yield name, f"bank {label} {density}", part.color, density

    def variable(self, l, suffix):
        """Build the pitch-dependent bodies with unique names for the CAD pattern."""
        return cartridge(l, l.stroke / 2, l.turns / 2, suffix)

    def cad(self, origin_mm):
        from robot.arm.bank.export import stack

        steps, colors = stack(self)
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
        return steps, names

    @cached_property
    def visuals(self):
        """Open view, one Newton visual per colour, in forearm metres."""
        l = self.layout
        groups = {}
        for _, part, angle in self.instances():
            groups.setdefault(part.color, []).append(part.solid.rotate((0, 0, angle)))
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
