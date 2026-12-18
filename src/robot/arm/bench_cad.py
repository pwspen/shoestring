"""Construct fixture solids in mm, emitting the same operations for SolidCraft."""

from math import pi

import manifold3d as mf
import trimesh

from robot.arm.spec import SpecError


class Part:
    def __init__(self, name: str, x: float = 0):
        self.name = name
        self.x = x
        self.solid = mf.Manifold()
        self.commands = []

    def _step(self, command, **params):
        self.commands.append({"command": command, "params": params})

    def _feature(self, tool, label, cut):
        name = f"{self.name} {label}"
        if not self.commands:
            self.solid = tool
            return {"operation": "new", "body_name": self.name, "name": name}
        self.solid = self.solid - tool if cut else self.solid + tool
        return {
            "operation": "cut" if cut else "join",
            "targets": [self.name],
            "name": name,
        }

    def box(self, label, corner, size, *, cut=False):
        tool = mf.Manifold.cube(size).translate(corner)
        x, y, z = corner
        self._step(
            "solid.box",
            corner=[x + self.x, y, z],
            length=size[0],
            width=size[1],
            height=size[2],
            **self._feature(tool, label, cut),
        )

    def round(self, label, base, diameter, height, axis="Z", *, cut=True, tip=None):
        end = diameter if tip is None else tip
        tool = mf.Manifold.cylinder(height, diameter / 2, end / 2, quality=128)
        rotation = {"X": (0, 90, 0), "Y": (-90, 0, 0), "Z": (0, 0, 0)}[axis]
        tool = tool.rotate(rotation).translate(base)
        x, y, z = base
        shape = (
            {"diameter": diameter}
            if tip is None
            else {"radius": diameter / 2, "top_radius": tip / 2}
        )
        self._step(
            "solid.cylinder" if tip is None else "solid.cone",
            base=[x + self.x, y, z],
            axis=axis,
            height=height,
            **shape,
            **self._feature(tool, label, cut),
        )

    def prism(self, label, points, start, depth, *, cut=False):
        """XY nut traps cut along Z, YZ braces grow along X. Points wind CCW."""
        tool = mf.CrossSection(points).extrude(depth)
        if cut:
            tool = tool.translate((0, 0, start))
            points = [(x + self.x, y) for x, y in points]
        else:
            tool = tool.transform(((0, 0, 1, start), (1, 0, 0, 0), (0, 1, 0, 0)))
            start += self.x
        sketch = f"{self.name} {label} outline"
        self._step(
            "sketch.create", plane="XY" if cut else "YZ", offset=start, name=sketch
        )
        for a, b in zip(points, points[1:] + points[:1]):
            self._step("sketch.line", points=[a, b])
        self._step("sketch.finish")
        self._step(
            "solid.extrude",
            sketch=sketch,
            distance=depth,
            **self._feature(tool, label, cut),
        )

    def mesh(self, *, print_pose=False):
        data = self.solid.to_mesh()
        mesh = trimesh.Trimesh(data.vert_properties[:, :3], data.tri_verts)
        if not mesh.is_volume or mesh.body_count != 1:
            raise SpecError(f"invalid fixture solid: {self.name}")
        if print_pose:
            if self.name != "stand":
                mesh.apply_transform(
                    trimesh.transformations.rotation_matrix(-pi / 2, (0, 1, 0))
                )
            mesh.apply_translation(-mesh.bounds[0])
        return mesh
