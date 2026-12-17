"""Kinematic and statics screens for the fixed-servo fit study, N and mm."""

import math
from dataclasses import dataclass
from itertools import combinations

import numpy as np
from manifold3d import Manifold

from robot.arm import clearance
from robot.arm.bank import check, detail
from robot.arm.bank.fixed import EAR, PIN_SPAN, SLOT
from robot.arm.spec import SpecError


@dataclass(frozen=True)
class Sample:
    pitch: float
    stroke: float
    walk: float
    ratio: float
    fleet: float
    axial: float
    side: float
    resultant: float
    bending: float
    drag: float
    tension: float


def sample(m, l, travel, walk):
    """Equal leg tensions. Guide reactions at two lands and a torsional couple."""
    start, touch, _ = m.contacts(l, travel, walk)
    lead = start - touch
    unit = lead / np.linalg.norm(lead)
    force = m.guide.tension
    ratio = 1 - unit[2]
    axial = force * ratio
    side = force * np.linalg.norm(unit[:2])
    fleet = math.degrees(math.asin(unit[1]))
    # The in-plane moments of equal tensions cancel at the axle. Include
    # the off-plane winding component and worst-direction spring offset.
    z = m.height - travel
    arm = touch - [m.x, 0, z]
    torque = np.cross(arm, unit * force) + np.cross([-l.idler, 0, 0], [0, 0, -force])
    bending = np.linalg.norm(torque[:2]) + axial * m.guide.offset * 1000
    # Resolve at the actual land centres, with the shortest opposing flat span.
    upper = m.seat - m.land / 2
    lower = (side * (z - upper) + bending) / m.span
    lever = (min(m.guide.key) - 2 * m.guide.corner) * 1000
    normals = side + 2 * lower + 2 * abs(torque[2]) / lever
    drag = m.guide.friction * normals / ratio
    tension = m.spring.rate * (m.guide.preload + travel / 1000) / ratio
    return Sample(
        l.radius * 2,
        travel,
        walk,
        ratio,
        fleet,
        axial,
        side,
        math.hypot(axial, side),
        bending,
        drag,
        tension,
    )


def strength(m, load):
    """Simply supported steel axle with central load, nominal ear and pin stresses."""
    d = m.axle
    return {
        "axle bending": 8 * load * PIN_SPAN / (math.pi * d**3),
        "axle double shear": 2 * load / (math.pi * d**2),
        "ear bearing": load / (2 * EAR * d),
        "stop pin double shear": 2 * load / (math.pi * SLOT**2),
        "key bearing at stop": load / (SLOT * m.guide.key[0] * 1000),
    }


def clear(a, b, label):
    if a.min_gap(b, 0.02) < 0.001:
        volume = (a ^ b).volume()
        if volume > 0.001:
            raise SpecError(f"{label} overlap {volume:.3f} mm³")


def geometry(m, l):
    """Check assembled station, both stops and a continuous neighbour envelope."""
    poses = []
    for t in (0, m.travel / 2, m.travel):
        solids = {p.name: p.solid for p in m.station(l, t, 0)}
        for name in ("Tendon", "Wrap", "Outlet"):
            del solids[name]
        if solids["Saddle"].min_gap(solids["Winder"], 2) < 1 - 1e-6:
            raise SpecError("drum lip too close to saddle")
        for a, b in combinations(solids, 2):
            clear(solids[a], solids[b], a + " / " + b)
        for part in m.fixed:
            for name, solid in solids.items():
                clear(solid, part.solid, name + " / " + part.name)
        for stop in (0, m.travel):
            pin = solids["Cross_pin"].translate((0, 0, t - stop))
            tower = solids["Saddle"]
            if (
                pin.min_gap(tower, 1) > 1e-5
                or (pin.translate((0, 0, 0.1 if not stop else -0.1)) ^ tower).volume()
                < 0.01
            ):
                raise SpecError("pin misses travel stop")
        poses.append(solids)
    # Adjacent cartridges can be anywhere in the stroke at the same time.
    swept = dict(poses[0])
    for k in ("Plunger", "Cross_pin", "Magnet", "Axle", "Idler", "Bearing"):
        swept[k] = Manifold.batch_hull([pose[k] for pose in poses])
    # All tangent and wrap positions remain in this corridor.
    outer = max(m.x + l.idler, *(m.contacts(l, t, 0)[0][0] for t in (0, m.travel)))
    swept["line"] = Manifold.cube(
        (outer - l.exit + l.line, l.walk + l.line, m.height + l.idler + l.line)
    ).translate((l.exit - l.line / 2, -(l.walk + l.line) / 2, 0))
    return swept


def tracking(m, l, t, walk, solids):
    """At winding edges and centre also test the relieved groove and idler lips."""
    _, _, angle = m.contacts(l, t, walk)
    path = detail.strand(m.path(l, t, walk), l.line / 2)
    drum = detail.grooved(
        l, solids["Winder"], m.drum_z, l.turns / 2 - walk / l.lead, -angle
    )
    clear(path, drum, "line / groove")
    clear(path, m.ring.board.solid, "line / PCB")
    # The exact arc runs on the root. Check both groove sidewalls outside it.
    for side in (-1, 1):
        cheek = Manifold.cube((32, 2, 32)).translate(
            (m.x - 16, 1.4 if side > 0 else -3.4, m.height - t - 16)
        )
        clear(path, solids["Idler"] ^ cheek, "line / rim")
    for name in (
        "Saddle",
        "Plunger",
        "Spring",
        "STS3215",
        "Strap_A",
        "Strap_B",
        "Hall",
        "PCB_bolt",
        "Connector",
    ):
        clear(path, solids[name], "line / " + name)
    return path, drum


def envelopes(m):
    """Use each installed drum and both extremes of the spring stroke."""
    swept = {}
    for l in channels(m):
        swept[l.pitch] = geometry(m, l)
    gap = math.inf
    for i, pitch in enumerate(m.layout.bank.pitches):
        for j, other in enumerate(m.layout.bank.pitches[:i]):
            for shape in swept[other].values():
                neighbor = shape.rotate((0, 0, (j - i) * m.layout.step))
                for own in swept[pitch].values():
                    gap = min(gap, own.min_gap(neighbor, min(gap, 10)))
    if gap < 1:
        raise SpecError(f"only {gap:.2f} mm between swept stations")
    return gap


def channels(m):
    pitches = m.layout.bank.pitches
    return [m.layout.channel(pitches.index(d)) for d in sorted(set(pitches))]


def screen(m):
    rows = []
    for l in channels(m):
        for t in np.linspace(0, m.travel, 11):
            for walk in np.linspace(-l.walk / 2, l.walk / 2, 21):
                rows.append(sample(m, l, t, walk))
    return rows


def check_tracking(m):
    for l in channels(m):
        for t in (0, m.travel):
            solids = {p.name: p.solid for p in m.station(l, t, 0)}
            for walk in (-l.walk / 2, 0, l.walk / 2):
                tracking(m, l, t, walk, solids)


def swept_pack(m):
    """Bound both stroke limits and all drum sizes for a full roll."""
    l = m.layout
    points = np.vstack(
        [
            p.solid.to_mesh().vert_properties[:, :3]
            for t in (0, m.travel)
            for channel in channels(m)
            for p in [*m.fixed, *m.station(channel, t, 0)]
        ]
    )
    # Rotation preserves radii. Circumscribe all hardware, including plugs.
    low, high = points[:, 2].min(), points[:, 2].max()
    radii = np.linalg.norm(points[:, :2], axis=1)
    radius = math.ceil(radii.max())
    # Bound the smaller clamp end separately for the rod sweep. The maximum
    # of radius minus a linear taper over a triangle occurs at a vertex.
    slope = (radius - l.bank.mount.clamp[1] * 500) / (l.plate_top - low)
    intercept = math.ceil(max(radii - slope * (points[:, 2] - low)))
    return clearance.RearPack(
        l.bank.setback + float(low) / 1000,
        float(high - low) / 1000,
        radius / 1000,
        taper=(intercept / 1000, float(slope)),
    )


def installation(m):
    l = m.layout
    length = check.passage(l.arm)
    # Continue the empty tube gauge through the new sensor ring. The six
    # identical pin sweeps stay outside it by symmetry at every roll angle.
    gauge = Manifold.cylinder(
        m.seat, l.bank.bore * 500 / math.cos(math.pi / 96), quality=96
    )
    clear(gauge, m.ring.board.solid, "gauge / PCB")
    for t in (0, m.travel):
        for part in m.station(l, t, 0):
            if part.name not in {"Tendon", "Outlet", "Wrap"}:
                clear(gauge, part.solid, "gauge / " + part.name)
    pack = m.pack
    gaps = check.installation(l, pack=pack)
    if min(gaps.values()) <= 0:
        raise SpecError(f"bank installation interference {gaps}")
    return length, pack, gaps
