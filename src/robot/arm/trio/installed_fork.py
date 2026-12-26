"""Optimize the stationary fork against the installed rotor, without changing it."""

import json
from dataclasses import replace
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import Manifold as M
from manifold3d import Mesh

from robot.arm import integrated, spec

from . import assembly, fork, fork_fit, links
from .fork_clamps import bearings as interfaces
from .fork_clamps import trim
from .fork_surface import blend
from .layout import P, box, pin

ROOT = Path("build/trio.installed_fork")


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
    # The sampled sweep governs density only. Its boundary must never
    # imprint stair steps on the final inner cheek.
    finish = trim(space) - box(
        front / 2 - 8, 0, -links.FRONT, front + 16, 2 * width, 2 * links.FRONT
    )
    return interfaces(), finish, space - stock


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
    previous = trimesh.load_mesh(integrated.ARCHIVE.with_name("fork01.stl"))
    vertices = previous.vertices - [0, 0, P.fork_flat]
    baseline = M(Mesh(vertices.astype("f"), previous.faces.astype("uint32")))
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
    required, stock, prohibited = domain()
    ref = fork_fit.original("support")
    old, _, pitches, screen, _ = fork.recipe()
    study = replace(
        old,
        required=required,
        allowed=stock,
        seed=ref,
        mirror_z=False,
        blend=blend,
        restore=M(),
        design_void=prohibited,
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
        # Preserve the axle center in XY and set the registration flat on the bed.
        mesh = assembly.mesh(body)
        mesh.apply_translation([0, 0, P.fork_flat])
        mesh.export(ROOT / "fork02.stl")

    return study, ref, pitches, validate, export
