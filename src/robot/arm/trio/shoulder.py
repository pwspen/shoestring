"""Coupled print studies. CAD in shoulder coordinates, solves in print coordinates."""

import itertools
import json
from dataclasses import asdict, replace
from pathlib import Path

import numpy as np
from manifold3d import Manifold as M
from manifold3d import OpType

from robot.arm import bench
from robot.arm.fea.volume import Study

from . import assembly, check, drive, fork, frame, links, rotor
from .layout import TRAVEL, P, R, S, box, housing, mount, pin

ROOT = Path("build/trio.shoulder")


def orient(name, body):
    return body.rotate((180 if name == "lift" else 90, 0, 0))


def installed(name, body):
    return body.rotate((180 if name == "lift" else -90, 0, 0))


def boundary(g, name):
    """Project force and moment exactly onto nodes near the loaded interfaces."""
    lift = name == "lift"
    face = -P.lift_face if lift else -P.height
    bolts = bench.MOTOR.output_holes
    seats = [(x, y, face) for x, y in bench.circle(bolts.count, bolts.circle * 500)]
    fixed = np.zeros(len(g.xyz), bool)
    nodes, weights = g.patch(seats, 4)
    fixed[nodes[weights > 0]] = True
    loads = {}
    if lift:
        patches = [
            [
                (P.seat + s, P.offset + y, z)
                for s in links.STATIONS
                for y, z in bench.circle(24, bench.BORE / 2)
            ]
        ]
    else:
        patches = [
            [(x, -z, y) for x, y in housing()] for z in (frame.LEFT, frame.RIGHT)
        ]
    for i, points in enumerate(patches):
        nodes, weights = g.patch(points, 5)
        ids = np.unique(nodes[weights > 0])
        xyz = g.xyz[ids]
        center = xyz.mean(axis=0)
        r = xyz - center
        inertia = np.eye(3) * (r * r).sum() - r.T @ r
        for sign in (-1, 1):
            if lift:
                force = np.array([-2 * P.pretension, P.gravity, 0])
                at = np.array([P.seat, P.offset, 0])
                moment = np.array([0, 0, sign * P.torque])
            else:
                force = np.array([2 * P.pretension, 0, -P.gravity])
                at = np.array([0, -(P.lift_face, P.drive_face)[i], 0])
                moment = np.array([0, sign * P.torque, 0])
            torque = moment + np.cross(at - center, force)
            f = g.load()
            f[ids] = force / len(ids) + np.cross(np.linalg.solve(inertia, torque), r)
            loads[f"seat{i} {sign}"] = f
    return fixed[:, None], loads


def insert(part):
    return M.batch_hull([part, part.translate((0, 2 * P.height, 0))])


def pinion(d):
    return pin(
        0,
        0,
        P.pinion_back - 2,
        d.r + P.groove_wall + 2,
        P.drive_face - P.pinion_back + 2,
    )


def workspace(name):
    """Computational bounds only. Disallow clipped solutions on every side."""
    if name == "lift":
        x, y, z = P.lift_grid_margin
        return box(
            P.seat / 2,
            0,
            P.lift_face - z,
            P.seat + 2 * (S + x),
            2 * (S + y),
            S - P.lift_face + 2 * z,
        )
    x, y, z = P.turret_grid_margin
    span = frame.RIGHT + 11 + z
    return box(
        0, (R - P.height) / 2, -span, 2 * (R + x), R + P.height + 2 * y, 2 * span
    )


def grid_gap(name, part, required):
    edges = np.array(workspace(name).bounding_box())
    bounds = np.array((part - required).bounding_box())
    return float(np.min((bounds - edges) * [1, 1, 1, -1, -1, -1]))


def lift_domain(d):
    face = P.lift_face
    clamp = links.socket(P.seat).translate((0, -P.offset, 0))
    pad = pin(0, 0, 0, bench.MOTOR.boss[0] * 500, bench.SEAT)
    required = clamp + mount(pad, 100).translate((0, 0, face))
    # Leave the split collar free to pinch and the tube free to slide in.
    stock = workspace("lift")
    stock -= links.along(P.seat, 0, 34 + 2, 2 * P.seat).translate((0, -P.offset, 0))
    for s in links.STATIONS:
        stock -= (
            pin(0, 0, -100, 5.5, 200)
            .rotate((90, 0, 0))
            .translate((P.seat + s, -P.offset, -29))
        )
    stock -= pin(0, 0, frame.LEFT, R + 2, frame.BACK - 4.8 + 2)
    stock -= pin(0, 0, frame.LEFT, 25, frame.BACK)
    stock -= insert(pinion(d))
    stock -= insert(pin(0, 0, P.drive_face, R + 2, frame.BACK))
    for side in (-1, 1):
        spans = [check.strand(d, q, side) for q in (-TRAVEL, 0, TRAVEL)]
        stock -= M.batch_hull(spans).minkowski_sum(M.sphere(2, quality=12))
    stock = mount(stock.translate((0, 0, -face)), 150).translate((0, 0, face))
    return required, stock


def study_for(name, required, stock, targets, pitch):
    return Study(
        orient(name, required),
        orient(name, stock),
        lambda g: boundary(g, name),
        P.young,
        P.poisson,
        targets,
        pitch=pitch,
        radius=max(P.rotor_filter, 1.6 * pitch),
        steps=P.rotor_steps,
        sharpening=(2, 4, 6, 9, 13, 18, 24),
        material=fork.profile(),
        score=lambda row, ref: row["grams"],
    )


def lift_study():
    return study_for("lift", *lift_domain(drive.select()), P.lift_targets, P.lift_pitch)


def ratios(meshes, base):
    return {
        metric: max(
            values[metric] / base["meshes"][pitch][case][metric]
            for pitch, cases in meshes.items()
            for case, values in cases.items()
        )
        for metric in ("work", "deflection", "peak")
    }


def fit_print(study, part, row, layers, pitches, base):
    trials = []
    grids = {}
    for walls, fill in [
        (5, P.rotor_design_fill),
        (6, P.rotor_design_fill),
        (7, P.rotor_design_fill),
        (study.material.walls, study.material.infill),
    ]:
        profile = replace(study.material, walls=walls, infill=fill)
        trial = dict(profile=asdict(profile), **layers.estimate(profile), meshes={})
        trials.append(trial)
        for h in pitches:
            if h not in grids:
                grids[h] = study.mesh(part, h)
            g = grids[h]
            trial["meshes"][str(h)] = g.assess(scale=layers.stiffness(g, profile))
            trial["ratios"] = ratios(trial["meshes"], base)
            # Evaluate the lightest profile and the standard print on both grids.
            if (
                len(trials) > 1
                and profile != study.material
                and max(trial["ratios"].values()) > 1
            ):
                break
        print(row["target"], walls, fill, trial["grams"], trial["ratios"], flush=True)
        if max(trial["ratios"].values()) <= 1 and trial["grams"] < base["grams"]:
            break
    trial = min(
        (t for t in trials if max(t["ratios"].values()) <= 1),
        key=lambda t: t["grams"],
        default=trials[0],
    )
    row.update(trial)
    row["prints"] = trials


def compare(name, study, reference, pitches, verify):
    folder = ROOT / name
    study.fit_print = fit_print

    def validate(part, row, base):
        scores = ratios(row["meshes"], base)
        row["ratios"] = scores
        part = installed(name, part)
        row["grid_gap"] = grid_gap(name, part, installed(name, study.required))
        if row["grid_gap"] < 0.01:
            return "Expand the computational grid"
        assembly.orient(name, part)
        verify(part, row)
        if reason := rotor.print_rejection(row["print"]):
            return reason
        if max(scores.values()) > 1:
            return "Above reference: " + str(scores)
        if row["grams"] >= base["grams"]:
            return "No mass saving"
        return ""

    try:
        part, report = study.compare(folder, orient(name, reference), pitches, validate)
    except ValueError as exc:
        if not str(exc).startswith("No passing topology"):
            raise
        report = {
            "selected": 0,
            "records": json.loads((folder / "comparison.json").read_text()),
        }
        part = orient(name, reference)
    (folder / "result.json").write_text(json.dumps(report, indent=2))
    return installed(name, part)


def lift_check(part, row):
    d = drive.select()
    row["bounds"] = part.bounding_box()
    parts = {"lift": part, "turret": frame.turret(), "pinion": d.pinion()}
    check.check_shoulder(parts)
    gaps = check.lift_sweep(d, parts)
    row["gap"] = min(r[1] for r in gaps if r[0] >= -35)


def pan(body):
    return body.rotate((-90, 0, 0)).translate((0, -P.height, frame.CENTER))


def sweep(body):
    # Bound each 5 degree arc by its endpoint hull inflated for chord error.
    padded = body.hull().minkowski_sum(M.sphere(2.4, quality=16))
    stations = [padded.rotate((0, 0, a)) for a in range(-35, 91, 5)]
    return M.batch_boolean(
        [M.batch_hull([a, b]) for a, b in itertools.pairwise(stations)], OpType.Add
    )


def turret_domain(d, lift):
    boss = bench.MOTOR.boss[0] * 500
    required = pan(mount(pin(0, 0, 0, boss, bench.SEAT), 200))
    stock = workspace("turret")
    span = stock.bounding_box()[-1]
    # Rotate the housing seats from the left to the right motor.
    for side in (-1, 1):

        def place(body, side=side):
            return body.rotate((0, 0 if side < 0 else 180, 0)).translate(
                (0, 0, frame.LEFT if side < 0 else frame.RIGHT)
            )

        stock -= place(insert(pin(0, 0, 0, R, frame.BACK - 4.8)))
        stock -= place(insert(pin(0, 0, frame.BACK - 4.8, boss, 4.8)))
        stock -= place(box(0, 0, -span, 39, 39, span))
        stock -= place(
            links.along(25, -21, 5, 40) if side < 0 else links.along(-65, -21, 5, 40)
        )
        bridge = frame.bridge().rotate((180, 0, 0)).translate((0, 0, -11))
        stock -= place(M.batch_hull([bridge, bridge.translate((0, 0, -span))]))
        for x, y in housing():
            bore = pin(x, y, -span, bench.CLEAR / 2, span + 1)
            required += place(pin(x, y, -11, 6, 11) - bore)
            stock -= place(bore)
            stock -= place(pin(x, y, -span, 6, span - 11))
    stock -= pan(pin(0, 0, -frame.BACK, R + 2, frame.BACK - 4.8 + 2))
    stock -= pan(pin(0, 0, -5, boss, 5))
    stock = pan(
        mount(stock.translate((0, P.height, -frame.CENTER)).rotate((90, 0, 0)), 200)
    )
    stock -= insert(pinion(d))
    stock -= insert(lift.hull())
    stock -= sweep(lift)
    for side in (-1, 1):
        stock -= sweep(
            M.batch_hull([check.strand(d, q, side) for q in (-TRAVEL, 0, TRAVEL)])
        )
    return required, stock


def turret_study(lift):
    study = study_for(
        "turret", *turret_domain(drive.select(), lift), P.turret_targets, P.turret_pitch
    )
    study.seed = orient("turret", frame.turret())
    study.connect = connect

    def bed(part, row):
        # Only trim actual oversize. Center the bed on this candidate, not the motor.
        _, lo, _, _, hi, _ = part.bounding_box()
        over = hi - lo - P.print_volume[1]
        if over <= 0:
            return part
        row["bed_trim_mm"] = over
        final = part.trim_by_plane((0, 1, 0), lo + over / 2).trim_by_plane(
            (0, -1, 0), -hi + over / 2
        )
        if (study.required - final).volume() > 0.001:
            raise ValueError("Printing would remove required interfaces")
        return final

    study.fit_interfaces = bed
    study.sharpening = ()
    study.radius = P.rotor_filter
    return study


def turret_check(lift, part, row):
    d = drive.select()
    parts = {"lift": lift, "turret": part, "pinion": d.pinion()}
    check.check_shoulder(parts)
    gaps = check.lift_sweep(d, parts)
    row["bounds"] = part.bounding_box()
    row["gap"] = min(min(r[1:]) for r in gaps if r[0] >= -35)


def run_turret(lift):
    study = turret_study(lift)
    study.optimize(ROOT / "turret")
    return compare(
        "turret",
        study,
        frame.turret(),
        P.turret_meshes,
        lambda part, row: turret_check(lift, part, row),
    )


def connect(cells, values, pitch):
    """Preserve density ridges to every screw before smoothing and opening."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import dijkstra
    from scipy.spatial import cKDTree

    tree = cKDTree(cells * pitch)
    i, j = tree.query_pairs(1.01 * pitch, output_type="ndarray").T
    cost = 1 / (0.01 + values**2)
    graph = coo_matrix((cost[i] + cost[j], (i, j)), shape=(len(cells),) * 2).tocsr()
    start = tree.query([0, 0, -P.height])[1]
    _, prev = dijkstra(graph, directed=False, indices=start, return_predecessors=True)
    connected = values.copy()
    for z in (frame.LEFT, frame.RIGHT):
        for x, y in housing():
            node = tree.query([x, -z, y])[1]
            while node != start:
                if node < 0:
                    raise ValueError("Bolt disconnected from pan in design domain")
                connected[node] = 1
                node = prev[node]
    return connected


def export(lift, turret):
    """Local fit pack only. The default arm and powered settings do not change."""
    import trimesh

    d = drive.select()
    parts = {"lift": lift, "turret": turret, "pinion": d.pinion()}
    summary = {"access_checks": check.check_shoulder(parts)}
    sweep_rows = check.lift_sweep(d, parts)
    np.savetxt(
        ROOT / "lift.csv", sweep_rows, delimiter=",", header="degrees,arm,lower,upper"
    )
    summary["minimum_gap"] = min(min(r[1:]) for r in sweep_rows if r[0] >= -35)
    summary["pinion_gap"] = lift.min_gap(parts["pinion"], 10)
    summary["strand_gap"] = min(
        lift.min_gap(check.strand(d, q, s), 10)
        for s in (-1, 1)
        for q in np.linspace(-TRAVEL, TRAVEL, 51)
    )
    if summary["strand_gap"] <= 0:
        raise ValueError("Check moving drive against lift")
    sc = trimesh.Scene()
    for name, color in (("lift", assembly.DRIVE), ("turret", assembly.PETG)):
        body = parts[name]
        data = json.loads((ROOT / name / "result.json").read_text())
        ref = data["records"][0]
        selected = data["records"][data["selected"]]
        summary[name] = {
            "selected": data["selected"],
            "reference_g": ref["grams"],
            "grams": selected["grams"],
            "ratios": selected.get("ratios"),
            "profile": selected.get("profile", asdict(fork.profile())),
        }
        assembly.orient(name, body).export(ROOT / f"{name}.stl")
        m = assembly.mesh(body)
        m.visual.face_colors = trimesh.visual.color.hex_to_rgba(color)
        sc.add_geometry(m.apply_scale(0.001), node_name=name, geom_name=name)
    sc.export(ROOT / "shoulder.glb")
    (ROOT / "summary.json").write_text(json.dumps(summary, indent=2))


def main():
    study = lift_study()
    study.optimize(ROOT / "lift")
    lift = compare("lift", study, links.lift(), P.rotor_meshes, lift_check)
    turret = run_turret(lift)
    export(lift, turret)


if __name__ == "__main__":
    main()
