"""Place the mid-stroke actuator bank rigidly in the rolling forearm frame."""

from functools import cached_property

from manifold3d import Manifold, OpType

from robot.arm import mesh

# The nose is at local Z=0. Positive bank Z goes back along forearm -X.
TILT = -90
# The parts around each station's tendon strand, drawn see-through like the tube.
GUIDES = frozenset({"Saddle", "Tube_clamp", "Nose"})


class BankModel:
    @property
    def clearance_diameter(self):
        return 2 * (self.pack.radius + self.layout.bank.radial_reserve)

    def instances(self):
        """Station number, part and rotation about the module axis. Zero is fixed."""
        for part in self.fixed:
            yield 0, part, 0
        for index, station in enumerate(self.stations):
            for part in station:
                yield index + 1, part, index * self.layout.step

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
            label = {
                "Nose": "laser-cut aluminium",
                "Saddle": "printed PETG",
                "Servo_clamp": "printed PETG",
                "Plunger": "printed PETG",
                "Tube_clamp": "printed PETG",
            }.get(part.name, part.color)
            yield name, f"bank {label} {density}", part.color, density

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
        """Open view, one Newton visual per colour, in forearm metres. The
        guides boxing in the tendon strands share the forearm tube's opacity."""
        l = self.layout
        faded = l.arm.links["forearm"].opacity
        groups = {}
        for _, part, angle in self.instances():
            opacity = faded if part.name in GUIDES else 1.0
            groups.setdefault((part.color, opacity), []).append(
                part.solid.rotate((0, 0, angle))
            )
        surfaces = []
        for (color, opacity), shapes in groups.items():
            shape = Manifold.batch_boolean(shapes, OpType.Add)
            mounted = (
                shape.rotate((0, TILT, 0))
                .scale(0.001)
                .translate((-l.bank.setback, 0, 0))
            )
            surfaces.append(
                mesh.colored_surface("bank/" + color[1:], color, mounted, opacity)
            )
        return surfaces
