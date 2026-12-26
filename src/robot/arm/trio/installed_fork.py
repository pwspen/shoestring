"""Optimize the stationary fork against the installed rotor, without changing it."""

import json
from dataclasses import replace
from pathlib import Path

import numpy as np
from manifold3d import Manifold as M

from robot.arm import bench, integrated, spec

from . import assembly, fork, fork_fit, links
from .layout import AXLE, P, bolt_y, box, pin

ROOT = Path("build/trio.installed_fork")


def trim(body):
    end = P.support_seat + P.socket
    body -= links.along(-end - 1, 0, bench.BORE / 2, P.socket + 1)
    body -= links.along(-P.support_seat - 1, 0, P.fork_throat, P.fork_lip + 1)
    body -= box(-end + P.socket / 2, -30, -1, P.socket + 2, 60, 2)
    body -= pin(0, 0, -50, AXLE.bore, 100)
    body -= box(25, 0, -50, 50, 1.6, 100)
    # Keep both outer clamp ends flush with the existing shaft.
    for side in (-1, 1):
        body -= pin(0, 0, links.END, 11, 40).scale((1, 1, side))
    for z in links.SCREWS:
        body -= bolt_y(17, z, 60)
        for side in (-1, 1):
            body -= (
                pin(0, 0, 9, 5.7, 60).rotate((-90 * side, 0, 0)).translate((17, 0, z))
            )
    for station in links.STATIONS:
        x = -P.support_seat - station
        body -= pin(x, -links.PINCH, -50, 2.25, 100)
        for side in (-1, 1):
            body -= pin(x, -links.PINCH, 9, 5.7, 50).scale((1, 1, side))
    return body


def datum():
    length, width = P.fork_land
    return box(
        -P.support_seat - P.socket / 2,
        0,
        -P.fork_flat,
        length,
        width,
        P.fork_flat - bench.BORE / 2,
    )


def interfaces():
    start = P.support_seat
    tube = links.along(
        -start - P.socket, 0, bench.BORE / 2 + 2.8, P.socket + P.fork_lip
    )
    for station in links.STATIONS:
        # Back each clamp washer into the sleeve without fixing a continuous rail.
        tube += M.batch_hull(
            [
                pin(-start - station, -y, -9, 7, 18)
                for y in (links.PINCH, bench.BORE / 2)
            ]
        )
    jaw = M.batch_hull(
        [
            pin(0, 0, links.FRONT, 10, P.fork_wall),
            box(17, 0, links.FRONT, 10, 18, P.fork_wall),
        ]
    )
    return trim(tube + datum() + jaw + jaw.mirror((0, 0, 1)))


def domain():
    end = P.support_seat + P.socket
    front, width = P.fork_space
    space = box(
        (front - end) / 2, 0, -P.fork_flat, front + end, 2 * width, 2 * P.fork_flat
    )
    stock = space ^ fork_fit.swept_region()
    # Leave smooth lands facing the running rim instead of a voxel imprint.
    d = integrated.drive(spec.active())
    allowance = P.fork_gap + 0.3
    rim = links.rounded(
        2 * d.r + P.groove_wall + allowance, P.rim_width + 2 * allowance, allowance
    )
    stock -= rim.translate((0, 0, P.rim_low - allowance))
    # Preserve the axial passage between the two shaft lands for the rotor and shims.
    stock -= box(front / 2, 0, -links.FRONT, front + 2, 2 * width, 2 * links.FRONT)
    stock -= pin(0, 0, -links.FRONT, 11, 2 * links.FRONT)
    for sign in (-1, 1):
        stock -= d.anchor(sign).insertion()
    return interfaces(), trim(stock)


def root_stress(study, part, pitches):
    """Compare the same band immediately ahead of the tube stop on both parts."""
    from robot.arm.fea.brick import equivalent
    from robot.arm.fea.printing import Layers

    layers = Layers(part, study.material)
    report = {}
    for pitch in pitches:
        grid = study.mesh(part, pitch)
        scale = layers.stiffness(grid, study.material)
        _, _, u = grid.solve(scale)
        x = grid.points[:, 0]
        region = (x > -P.support_seat) & (x < -P.support_seat + P.fork_root_band)
        cases = {}
        for negative, positive in study.reversals:
            a, b = grid.names.index(negative), grid.names.index(positive)
            delta = (u[:, a] - u[:, b]) / 2
            stress = equivalent((delta[grid.dofs] @ grid.stress.T) * scale[:, None])
            cases[negative.split()[0]] = {
                "root_peak_MPa": float(stress[region].max()),
                "root_p95_MPa": float(np.percentile(stress[region], 95)),
                "part_peak_MPa": float(stress.max()),
                "deflection_mm": max(
                    float(np.linalg.norm(u[:, i].reshape(-1, 3), axis=1).max())
                    for i in (a, b)
                ),
            }
        report[str(pitch)] = cases
    return report


def verify(study, part, folder):
    fork_fit.gauges(part)
    baseline = fork_fit.original("support")
    band = P.fork_root_band
    root = box(
        -P.support_seat + P.fork_lip + band / 2,
        0,
        -links.FRONT,
        band,
        2 * P.fork_space[1],
        2 * links.FRONT,
    )
    report = {"added_inside_mm3": (part ^ root).volume() - (baseline ^ root).volume()}
    for key, body in [("reference", baseline), ("selected", part)]:
        report[key] = root_stress(study, body, P.fork_checks)
    report["clearance_mm"] = fork_fit.sweep(part, folder)
    (folder / "fit.json").write_text(json.dumps(report, indent=2) + "\n")


def recipe():
    required, stock = domain()
    ref = fork_fit.original("support")
    old, _, pitches, screen, _ = fork.recipe()
    study = replace(
        old,
        required=required,
        allowed=stock,
        seed=ref,
        mirror_z=False,
        blend=None,
        pitch=P.fork_pitch,
        targets=P.fork_fractions,
        refine_surface=True,
        sharpening=(2, 4, 6, 9, 13, 18, 24),
    )

    def validate(body, row, base):
        fork_fit.gauges(body)
        front, width = P.fork_space
        _, y0, _, x1, y1, z1 = body.bounding_box()
        if min(front - x1, width + y0, width - y1, P.fork_flat - z1) < 0.01:
            return "Expand the design grid"
        return screen(body, row, base)

    def export(body, analysis):
        verify(study, body, ROOT)
        # Preserve the axle center in XY and set the registration pad on the bed.
        mesh = assembly.mesh(body)
        mesh.apply_translation([0, 0, P.fork_flat])
        mesh.export(ROOT / "fork01.stl")

    return study, ref, pitches, validate, export
