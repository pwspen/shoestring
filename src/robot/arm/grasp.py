"""Split-pad tool mechanics in SI units. Positive root angles open the hand.

Rows are physical hinges in Newton tree order. Channels follow the three
tool ports (+Y, -Y, bottom). A floating pulley takes up the mean branch
travel and transmits half its input force to each branch.
"""

from math import cos, hypot, radians, sin

import numpy as np
from scipy.spatial.transform import Rotation

from robot.arm import bowden, cardan, catalog, tool
from robot.arm.spec import SpecError

PORTS = ("thumb", "pair", "splay")
AXES = (
    "thumb",
    "splay",
    "pair",
    "middle_splay",
    "middle",
    "thumb_bend",
    "index_bend",
    "middle_bend",
)
ROOTS = (0, 2, 4)
BENDS = (5, 6, 7)
YAW = (1, 3)


def tip(f, side=1, lane=0):
    """Material point on each cap tangent to the pinch plane when closed."""
    a = radians(f.bend)
    return (f.distal + f.radius * sin(a), -side * f.radius * cos(a), -lane * f.lane)


def transforms(hinges, q):
    posed = {"hand": (np.zeros(3), Rotation.identity())}
    for j, v in zip(hinges, q, strict=True):
        pos, r = posed[j.parent]
        posed[j.child] = (
            pos + r.apply(j.at),
            r * Rotation.from_rotvec(np.array(j.axis) * v),
        )
    return posed


def spring_span(f, a):
    """Space for square spring ends between the angled tails, allowing pivoting seats."""
    return 2 * (f.lane - f.tail * sin(a)) - (f.rib + f.return_od * sin(a)) / cos(a)


def check_mount(arm, drive):
    """Bound the whole return sweep in the spacer gap and the plate window."""
    f, t = arm.fingers, arm.tripod
    pivot = f.station - f.setback
    rear = tool.face(t)
    half, height = (v / 2 for v in f.window)
    radius = f.return_od / 2
    stock = catalog.load()
    bolt = stock.bolts["m3"]
    if not (
        f.material in ("petg", "aluminium")
        and 0 < f.plate <= pivot - rear - f.pin / 2 - t.running
        and f.bearing > 0
        and f.rib > f.pin / 2 + t.running
        and f.tail > f.rib
    ):
        raise SpecError("invalid hand plate or yaw bearing")
    # The rear corner sweeps a circle. The spring moves forward monotonically.
    if (
        pivot - hypot(f.tail + radius, f.rib / 2) < rear - t.stand + t.running
        or pivot - f.tail * cos(drive.spread) + radius > rear - t.running
        or half < max(f.rib / 2, radius) + t.running
        or height < f.lane + f.rib + t.running
        or height >= t.pattern / 2 + t.waist
    ):
        raise SpecError("splay spring or tails exceed window or spacer gap")
    # Project the swept return onto Y. Reserve both bearing walls at the mounts.
    inside = f.offset - half
    if inside <= stock.cardan.hub_od / 2 + t.running:
        raise SpecError("splay return reaches thrust disk")
    if (
        inside
        <= max(abs(h.at[0]) for h in cardan.holes(True)) + bolt.head[0] / 2 + t.running
    ):
        raise SpecError("splay return reaches hub screw heads")
    *mounts, key = tool.pattern(t)
    if (
        inside <= abs(key.at[0]) + bolt.nut[0] / 2 + t.running
        or tool.key_length(t) > t.plate + t.stand + f.plate
    ):
        raise SpecError("hand plate does not clear register screw")
    if (
        inside - f.bearing
        <= max(abs(h.at[0]) for h in mounts)
        + max(stock.spacers["m3"].outer, bolt.head[0]) / 2
        + t.running
    ):
        raise SpecError("yaw bearing reaches mount spacers or screw heads")
    faces, contacts, _ = bowden.hand_tangents(arm)
    spans = np.linalg.norm(contacts - faces, axis=1)
    if np.any(spans < np.asarray(f.link_open) + t.link_length / 2 + t.clearance):
        raise SpecError("insufficient straight lead ahead of finger outlet")
    if f.lane - f.barrel / 2 - f.ear - t.clearance < t.link_od / 2 + t.clearance:
        raise SpecError("pair disconnect cannot pass between forks")


class Drive:
    def __init__(self, arm):
        self.f = f = arm.fingers
        self.closed, self.open = map(radians, f.curl_range)
        self.bend = radians(f.bend)
        self.spread = radians(f.splay)
        if not (
            self.closed < 0 < self.open
            and 0 < f.bend < f.limit < 90
            and 0 < f.curl_splay <= f.splay < 90
            and 0 < f.release_open < f.curl_range[1]
            and f.knuckle >= arm.tripod.cord_bend
            and f.lane > f.radius > f.core > f.wall > 0
            and min(f.proximal / 2, f.distal) > f.relief > f.radius
            and f.lane - f.tail * sin(self.spread) > f.rib
            and f.barrel + 2 * (f.ear + arm.tripod.clearance) < 2 * f.lane
            and f.setback > f.relief + f.rib / 2
            and min(f.gradient, f.rate, f.preload, f.pair_preload, f.compression) > 0
        ):
            raise SpecError("incompatible finger geometry or travel")
        if spring_span(f, self.spread) <= f.return_wire * f.return_turns:
            raise SpecError("splay spring reaches solid height")
        self.ratio = self.bend / self.open
        self.pinch = self.travel(self.pose(0, 0, 0))
        self.stop = (self.open - self.closed) * (1 + self.ratio)
        if self.stop >= self.open - self.closed + radians(f.limit):
            raise SpecError("distal stop reached before root")
        self.stroke = self.travel(self.pose(self.closed, self.closed, self.spread))
        for far, stroke in zip(f.link_open, self.stroke, strict=True):
            if far - stroke <= arm.tripod.link_length / 2:
                raise SpecError("finger disconnect hits socket")

    def pose(self, thumb, pair, splay):
        """Below pinch, interpolate tendon travel through the root stop."""

        def curl(q):
            if q >= 0:
                return q, (self.open - q) * self.ratio
            extra = q / self.closed * (radians(self.f.limit) - self.bend - self.closed)
            root = max(self.closed, -extra / (1 + self.ratio))
            return root, self.bend + extra + root

        thumb, a = curl(thumb)
        pair, b = curl(pair)
        return np.array([thumb, splay, pair, splay, pair, a, b, b])

    def command(self, thumb, pair, splay, compliance):
        travel = self.travel(self.pose(thumb, pair, splay))
        drum = travel + compliance * self.bias(travel)
        # Seat the split pad only on the final approach to a centred pinch.
        drum[:2] += max(
            0, self.f.seat - travel[2] - max(abs(self.pinch[:2] - travel[:2]))
        )
        return drum

    def branches(self, q):
        return self.f.knuckle * (self.open - q[list(ROOTS)] + q[list(BENDS)])

    def travel(self, q):
        a, b, c = self.branches(q)
        return np.array([a, (b + c) / 2, self.f.tail * (sin(q[1]) + sin(q[3])) / 2])

    def bias(self, travel):
        """Ideal upstream forces to balance springs in free space."""
        f = self.f
        curl = np.array([f.preload, f.pair_preload]) + f.gradient * (
            np.minimum(travel[:2] / f.knuckle, self.stop) / (1 + self.ratio)
            + np.maximum(travel[:2] / f.knuckle - self.stop, 0) / self.ratio
        )
        return np.array(
            [curl[0], 2 * curl[1], 2 * (f.compression + 2 * f.rate * travel[2])]
        )

    def forces(self, q, v, pulls):
        """Virtual work of the three lines, six torsion springs and one compression spring."""
        f = self.f
        tau = -f.damping * v
        for i, j, force in zip(
            ROOTS, BENDS, (pulls[0], pulls[1] / 2, pulls[1] / 2), strict=True
        ):
            preload = f.preload if i == 0 else f.pair_preload
            tau[i] += f.knuckle * (preload + f.gradient * (self.open - q[i]) - force)
            tau[j] += f.knuckle * (force - preload - f.gradient * q[j] / self.ratio)
        compression = f.tail * (sin(q[1]) + sin(q[3]))
        net = pulls[2] / 2 - f.compression - f.rate * compression
        match = f.synchronizer * (q[1] - q[3])
        tau[1] += net * f.tail * cos(q[1]) - match
        tau[3] += net * f.tail * cos(q[3]) + match
        self._pads(q, v, tau)
        return tau

    def _pads(self, q, v, tau):
        """Two soft sphere contacts at the seam. Playground filters robot self-contact."""
        f = self.f

        # Quick rejection by distance to the palm centre plane.
        def centre(i, j):
            a, b = q[i], q[i] - q[j]
            return (
                f.proximal * cos(a) + f.distal * cos(b),
                f.proximal * sin(a) + f.distal * sin(b),
            )

        x, y = centre(0, 5)
        if y + 2 * f.offset - f.distal >= 2 * f.radius:
            return
        for i, j, k in ((2, 6, 1), (4, 7, 3)):
            u, w = centre(i, j)
            dy = 2 * f.offset + y + w
            if dy >= 2 * f.radius:
                continue
            c, s = cos(q[k]), sin(q[k])
            dx = x + f.setback - (u + f.setback) * c - f.lane * s
            z = (u + f.setback) * s + f.lane * (1 - c)
            distance = (dx * dx + dy * dy + z * z) ** 0.5
            if not 0 < distance < 2 * f.radius:
                continue
            # Derivative of centre distance w.r.t. the five active hinge
            # coordinates. Its transpose maps normal force back to torques.
            along = -c * dx + s * z
            axes = [0, 5, i, j, k]
            jac = (
                np.array(
                    [
                        -y * dx + x * dy,
                        f.distal * (sin(q[0] - q[5]) * dx - cos(q[0] - q[5]) * dy),
                        -w * along + u * dy,
                        f.distal * (sin(q[i] - q[j]) * along - cos(q[i] - q[j]) * dy),
                        (z - f.lane) * dx + (x + f.setback - dx) * z,
                    ]
                )
                / distance
            )
            force = f.contact * (2 * f.radius - distance) - f.pad_loss * (jac @ v[axes])
            tau[axes] += jac * max(0, force)
