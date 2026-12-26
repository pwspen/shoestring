"""SolidCraft features in an orthonormal part frame, lengths in mm."""

import numpy as np

X, Y, Z = np.eye(3)


def step(command, **params):
    return {"command": command, "params": params}


class Body:
    def __init__(self, name, origin, rotation=None):
        self.name = name
        self.origin = np.asarray(origin)
        self.rotation = np.eye(3) if rotation is None else np.asarray(rotation)
        self.steps = []
        self.count = 0

    def at(self, point):
        return self.origin + self.rotation @ point

    def feature(self, command, label, mode=None, **params):
        self.count += 1
        op = mode or ("new" if self.count == 1 else "join")
        target = {"body_name": self.name} if op == "new" else {"targets": [self.name]}
        self.steps.append(
            step(
                "solid." + command,
                name=f"{self.name} {label}",
                operation=op,
                **params,
                **target,
            )
        )

    def cylinder(self, label, base, radius, length, axis=Z, cut=False):
        self.feature(
            "cylinder",
            label,
            "cut" if cut else None,
            base=self.at(base),
            radius=radius,
            height=length,
            axis=self.rotation @ axis,
        )

    def box(self, label, center, size, cut=False):
        a, b, c = abs(self.rotation) @ size
        self.feature(
            "box",
            label,
            "cut" if cut else None,
            center=self.at(center),
            length=a,
            width=b,
            height=c,
        )

    def outline(self, label, points, origin, u=X, v=Y):
        name = f"{self.name} {label} profile"
        plane = {
            "origin": self.at(origin),
            "x_dir": self.rotation @ u,
            "y_dir": self.rotation @ v,
        }
        self.steps.extend(
            [
                step("sketch.create", name=name, plane=plane),
                step("sketch.line", points=points, closed=True),
                step("sketch.finish"),
            ]
        )
        return name

    def extrude(self, label, points, z, height, mode=None, u=X, v=Y):
        name = self.outline(label, points, z * np.cross(u, v), u, v)
        self.feature("extrude", label, mode, sketch=name, distance=height)

    def path(self, label, points):
        name = f"{self.name} {label} route"
        self.steps.extend(
            [
                step("sketch.create3d", name=name),
                step("sketch.spline3d", points=[self.at(p) for p in points]),
                step("sketch.finish"),
            ]
        )
        return {"path_sketch": name, "path": ["w1"]}

    def pipe(self, label, points, diameter, cut=False):
        self.feature(
            "pipe",
            label,
            "cut" if cut else None,
            diameter=diameter,
            **self.path(label, points),
        )
