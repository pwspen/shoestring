"""What a run sends rerun each frame, packed into few entities. See stream.md.

Newton's rerun viewer logs every part as its own entity every frame, and every
scalar as its own entity: about 4 MB/s for the arm at 50 Hz, more than a
browser keeps up with. `pack` takes over the per-frame logging of a Newton
viewer: each part's mesh is logged once under its body, each frame logs one
transform per body, and the scalars logged in a frame go out as one entity per
group (`torque/<joint>` → `torque`, a series per joint), both at `RATE`.
"""

# Newton's viewer internals are untyped; this follows them.
# pyright: reportAttributeAccessIssue=false, reportOptionalMemberAccess=false

import math
import time
from collections.abc import Callable
from typing import Any

import rerun as rr

from robot.readouts import joint_lines

RATE = 50.0  # Hz the 3D view and the scalars are drawn at
# A cycle that comes a little early still draws, so a loop at `RATE` draws
# every cycle instead of every other; a loop twice as fast still draws half.
SLACK = 0.8
STATIC_EVERY = 10.0  # s between resends of what's logged once


def label(name: str) -> str:
    """The last part of a Newton label, `/` free so it can name an entity."""
    return name.rsplit("/", 1)[-1].replace(" ", "_") or "body"


def rgba(color: Any, opacity: float) -> list[int]:
    rgb = [round(255 * min(1.0, max(0.0, float(c)))) for c in color]
    return [*rgb, round(255 * min(1.0, max(0.0, opacity)))]


class Bodies:
    """The model as meshes under one transform per body."""

    def __init__(self, viewer: Any) -> None:
        from newton import GeoType

        model = viewer.model
        names = [label(n) for n in model.body_label]
        self.bodies: dict[int, str] = {}
        self.materials = {}
        self.parts: list[tuple[str, dict[str, Any]]] = []
        for batch in viewer._shape_instances.values():
            shown = viewer._should_show_shape(batch.flags, batch.static, batch.geo_type)
            mesh = viewer._meshes.get(viewer._qualify(batch.mesh))
            if not shown or mesh is None or not batch._populated_count:
                continue
            rows = batch._populated
            for i in range(batch._populated_count):
                body = int(rows["parents"][i])
                parent = "world" if body < 0 else names[body]
                if body >= 0:
                    self.bodies[body] = f"/model/bodies/{parent}"
                xform, scale = rows["xforms"][i], rows["scales"][i]
                path = f"/model/bodies/{parent}/{label(batch.name)}_{i}"
                color = rgba(rows["colors"][i], rows["opacities"][i])
                # Playground primitives and the thumb's payload keep their colors.
                if batch.geo_type == GeoType.MESH:
                    self.materials[path] = (parent, color)
                self.parts.append(
                    (
                        path,
                        {
                            "mesh": rr.Mesh3D(
                                vertex_positions=mesh["points"],
                                triangle_indices=mesh["indices"],
                                vertex_normals=mesh["normals"],
                                albedo_factor=color,
                            ),
                            "place": rr.Transform3D(
                                translation=xform[:3],
                                quaternion=rr.Quaternion(xyzw=xform[3:7]),
                                scale=scale,
                            ),
                        },
                    )
                )

        # A caption lives in the same body frame as its shape, so the body's
        # transform carries it along without another per-frame log.
        self.captions: dict[str, rr.Points3D] = {}
        for i, name in enumerate(model.shape_label):
            if name.startswith("caption/"):
                body = int(model.shape_body.numpy()[i])
                if body in self.bodies:
                    self.captions[f"{self.bodies[body]}/caption{i}"] = rr.Points3D(
                        [model.shape_transform.numpy()[i, :3]],
                        radii=[0.001],
                        colors=[(255, 255, 255)],
                        labels=[name.removeprefix("caption/")],
                    )

    def recolor(self, colors: dict[str, list[int]]) -> None:
        """Change just the static material, including on future reconnects."""
        for path, part in self.parts:
            if path not in self.materials:
                continue
            body, original = self.materials[path]
            rgba_value = [*colors[body], original[3]] if body in colors else original
            part["mesh"].albedo_factor = rgba_value
            rr.log(path, part["mesh"], part["place"], static=True)

    def send_meshes(self) -> None:
        for path, part in self.parts:
            rr.log(path, part["mesh"], part["place"], static=True)
        for path, caption in self.captions.items():
            rr.log(path, caption, static=True)

    def log(self, state: Any) -> None:
        q = state.body_q.numpy()
        for body, path in self.bodies.items():
            rr.log(
                path,
                rr.Transform3D(
                    translation=q[body, :3], quaternion=rr.Quaternion(xyzw=q[body, 3:7])
                ),
            )


class Scalars:
    """A frame's scalars, sent as one entity per group with a series per name."""

    def __init__(self) -> None:
        self.frame: dict[str, float] = {}
        self.series: dict[str, list[str]] = {}  # group → names, in first-seen order

    def add(self, name: str, value: float) -> None:
        self.frame[name.strip("/")] = float(value)

    def send(self) -> None:
        groups: dict[str, dict[str, float]] = {}
        for name, value in self.frame.items():
            group, _, series = name.partition("/")
            groups.setdefault(group, {})[series or group] = value
        self.frame = {}
        for group, values in groups.items():
            names = self.series.setdefault(group, [])
            added = [n for n in values if n not in names]
            names.extend(added)
            if added:
                self.style(group)
            rr.log(group, rr.Scalars([values.get(n, math.nan) for n in names]))

    def style(self, group: str | None = None) -> None:
        for name in [group] if group else list(self.series):
            names = self.series[name]
            lines = (
                joint_lines(names)
                if name == "motor_load"
                else rr.SeriesLines(names=names)
            )
            rr.log(name, lines, static=True)


class Rate:
    """How many times a second something happens, smoothed."""

    def __init__(self) -> None:
        self.hz = 0.0
        self.last: float | None = None

    def tick(self, now: float, count: int = 1) -> float:
        """`count` more happened by `now` since the last tick."""
        if self.last is not None and now > self.last:
            hz = count / (now - self.last)
            self.hz = 0.9 * self.hz + 0.1 * hz if self.hz else hz
        self.last = now
        return self.hz


def due(drawn: float, now: float, rate: float = RATE) -> bool:
    """Whether a frame last drawn at `drawn` is due again at `now`."""
    return now - drawn >= SLACK / rate


def pack(viewer: Any, rate: float = RATE) -> Callable[[], None]:
    """Take over `viewer`'s per-frame logging once it has a model; returns
    what sends everything logged once again, for a new server.

    After set_model, add_overlay registers a draw(frame, refresh) callback
    for that model. Refresh requests static data and the current pose even
    if unchanged, on the first drawn frame and after each resend.
    """
    bodies: list[Bodies] = []
    overlays: list[Callable[[Any, bool], None]] = []
    refresh = True
    scalars = Scalars()
    state = {"drawn": -math.inf, "static": time.perf_counter(), "drawing": False}
    drawn = Rate()
    set_model = viewer.set_model

    def resend() -> None:
        nonlocal refresh
        refresh = True
        for each in bodies:
            each.send_meshes()
        scalars.style()
        rr.send_blueprint(viewer._get_blueprint(), make_active=False)

    def model(model: Any) -> None:
        overlays.clear()
        set_model(model)  # Newton builds its batches and meshes, logs nothing
        bodies[:] = [Bodies(viewer)] if model is not None else []
        resend()

    def log_state(frame: Any) -> None:
        """Draws every 1/`rate` s; the frames between are skipped whole."""
        nonlocal refresh
        now = time.perf_counter()
        state["drawing"] = due(state["drawn"], now, rate)
        if not state["drawing"]:
            return
        state["drawn"] = now
        if drawn.tick(now):
            scalars.add("rate/draw", drawn.hz)
        for each in bodies:
            each.log(frame)
        if now - state["static"] >= STATIC_EVERY:
            state["static"] = now
            resend()
        for draw in overlays:
            draw(frame, refresh)
        refresh = False

    def end_frame() -> None:
        if state["drawing"]:
            scalars.send()
        scalars.frame = {}

    def recolor(colors: dict[str, list[int]]) -> None:
        for each in bodies:
            each.recolor(colors)

    viewer.add_overlay = overlays.append
    viewer.recolor = recolor
    viewer.set_model = model
    viewer.log_state = log_state
    viewer.log_scalar = lambda name, value, **_: scalars.add(name, value)
    viewer.end_frame = end_frame
    return resend
