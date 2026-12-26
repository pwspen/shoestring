"""Alternative tapered fingers. Straight TPU envelopes, with an internal curl line."""

from math import asin, atan2, cos, hypot, sin
from pathlib import Path

import numpy as np
from manifold3d import Manifold as M
from scipy.optimize import brentq

from robot.arm import spec
from robot.arm.bank.detail import strand
from robot.arm.paddle import drive, export
from robot.arm.paddle import geometry as g
from robot.arm.paddle.model import Pose, Study, X, Y, Z


class Fin:
    """Local X from the pin, Y toward the back, Z along the pin."""

    def __init__(self, s):
        self.s = s
        p = s.p
        self.r = r = p.ribs
        self.face = -s.f.radius
        self.tip = s.first + s.f.distal + s.f.radius
        self.entry = s.split_end + 2 * r.rounding
        self.pitch = drive.drum(s)
        self.offset = p.lever[0]
        self.bore = s.arm.finger_trial.lane / 2
        self.stop = s.arm.finger_trial.anchor / 2
        if not (
            0 < r.skin < r.rounding < min(r.depth) / 2
            and 0 < r.web < r.skin
            and r.count > 0
            and s.arm.tendon.line / 2 < self.bore < self.stop < min(r.window) / 2
            and s.arm.tripod.cord_bend <= min(self.pitch, r.guide)
            and self.entry
            < r.seat - 2 * r.skin
            < r.seat + r.window[0]
            < self.tip - r.rounding
            and self.face + r.skin < -self.offset - r.window[1] / 2
        ):
            raise spec.SpecError("fin skins, cord bend or anchor window do not fit")
        self.pinch = brentq(self.half_gap, s.lo, 0)
        self.route = self.path()
        self.shapes = [self.branch(pair) for pair in (False, True)]

    def half_gap(self, opening):
        """Support point on the rounded corner, valid for inward rotations."""
        radius = self.r.rounding
        return (
            self.s.f.offset
            + (self.tip - radius) * sin(opening)
            + (self.face + radius) * cos(opening)
            - radius
        )

    def path(self):
        """Common internal tangent between drum and reverse arc into the bore."""
        x = self.entry
        y = self.offset + self.r.guide
        angle = asin((self.pitch + self.r.guide) / hypot(x, y)) - atan2(y, x)
        drum = self.pitch * np.array([sin(angle), -cos(angle), 0])
        angles = np.linspace(angle, 0, 25)
        arc = [x, -y, 0] + self.r.guide * np.column_stack(
            (-np.sin(angles), np.cos(angles), np.zeros_like(angles))
        )
        return np.vstack([drum, arc, [self.r.seat, -self.offset, 0]])

    def branch(self, pair):
        s, r = self.s, self.r
        # Keep a running gap between the two soft branches beyond the heel.
        inside = s.f.lane - s.arm.tripod.clearance
        width = inside + s.f.radius if pair else s.p.flex[2]
        z = (s.f.radius - inside) / 2 if pair else 0
        start = s.split_end

        # Concentric corner radii keep a uniform skin on the taper.
        def shell(inset):
            return M.batch_hull(
                [
                    g.pin((x, y, z), r.rounding - inset, width + 2 * inset)
                    for x, d in (
                        (start + r.rounding, r.depth[0]),
                        (self.tip - r.rounding, r.depth[1]),
                    )
                    for y in (self.face + r.rounding, self.face + d - r.rounding)
                ]
            )

        blank = shell(0)
        end = r.seat - 2 * r.skin
        height = max(r.depth)
        void = shell(r.skin) ^ g.box(
            ((self.entry + end) / 2, 0, z), (end - self.entry, 2 * height, 2 * width)
        )
        # Leave diagonal webs between the through-windows.
        dx = r.lean * 2 * height
        half = r.web * hypot(1, r.lean) / 2
        for base in np.linspace(self.entry, end - r.lean * height, r.count + 2)[1:-1]:
            web = g.strip(
                [
                    (base - half, self.face),
                    (base + half, self.face),
                    (base + dx + half, self.face + 2 * height),
                    (base + dx - half, self.face + 2 * height),
                ],
                2 * width,
            )
            void -= web
        fin = blank - void
        # A side window receives the stopper. The drill runs only to this window.
        length, depth = r.window
        pocket = g.box(
            (r.seat + length / 2, -self.offset, z), (length, depth, 2 * width)
        )
        fin -= pocket
        fin -= shell(r.skin).trim_by_plane(X, r.seat + length + r.skin)
        fin -= strand(
            np.vstack([self.route, self.route[-1] + length / 2 * X]), self.bore
        )
        # Raise the underside of the lateral web to clear the approaching line.
        floor = -self.offset + self.bore + s.arm.tripod.clearance
        back = s.p.lateral[1] / 2
        root = g.box(
            ((s.p.heel + start) / 2, (floor + back) / 2, 0),
            (s.p.lateral[0], back - floor, s.p.lateral[2] if pair else width),
        )
        return root + fin

    def parts(self, opening, *, returns=True):
        s = self.s
        q = Pose(opening, 0)
        yield "frame", g.frame(s), "344964"
        yield "palm", g.palm(s), "f3ac47"
        for i, label in enumerate(("thumb", "fork")):
            yield label + " axle", g.axle(s, i), "bccada"
            drum = g.pivot(s, i)
            yield label + " drum", drum, "6584a4"
            body = g.heel(s, q, i, returns=returns)
            for lane in [1, -1] if i else [0]:
                frame = s.frames(q, lane)[0]
                body += frame.place(self.shapes[i])
                for name, m, color in self.line():
                    yield f"{label} {lane} {name}", frame.place(m), color
            yield label + " TPU", body - drum, "169ba7" if i else "3bbccc"

    def line(self):
        yield "braid", strand(self.route, self.s.arm.tendon.line / 2), "ffd23e"
        at = self.route[-1] + self.stop * X
        yield (
            "stop envelope",
            g.pin(np.zeros(3), self.stop, 2 * self.stop)
            .rotate((0, 90, 0))
            .translate(at),
            "f27835",
        )

    def inspection(self):
        """Pinch and a lengthwise section at the same scale, viewed from +Z."""
        yield from self.parts(self.pinch)
        # Cut through the channel centre. Leave braid and knot envelope whole.
        shift = self.s.pin * X + (self.s.f.offset + 2 * self.r.depth[0]) * Y
        yield "section", self.shapes[0].trim_by_plane(-Z, 0).translate(shift), "3bbccc"
        for name, m, color in self.line():
            yield "section " + name, m.translate(shift), color


def write(fin, folder):
    folder.mkdir(parents=True, exist_ok=True)
    for name, parts in (
        ("open", fin.parts(fin.s.hi)),
        ("pinch", fin.parts(fin.pinch)),
        ("inspection", fin.inspection()),
    ):
        model = export.checked_model(name, parts)
        model.export(folder / f"{name}.glb")


def main():
    fin = Fin(Study(spec.load(split=True)))
    folder = Path("build/ribbed")
    write(fin, folder)
    print(
        f"HOLD · inspect {folder}/inspection.glb. Straight pinch at {-np.degrees(fin.pinch):.2f}° inward per side."
    )
    print(
        f"{2 * fin.bore * 1000:.1f} mm channel, {fin.s.arm.tendon.line * 1000:.1f} mm braid, {2 * fin.stop * 1000:.1f} mm stopper allowance."
    )


if __name__ == "__main__":
    main()
