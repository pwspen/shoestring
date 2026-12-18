"""Compare the shoulder and counterbalance as isolated plates."""

from dataclasses import asdict, replace

from netgen.occ import Y

from robot.arm.fea import frame_loads, geometry, relief, search
from robot.arm.fea.elastic import Elastic, Port


def fixed(p, body):
    if p.name == "turret_side":
        body.faces.Min(Y).name = "root"
        return "root"
    if p.name == "balance_web":
        return "bore0|bore1"
    note = "M3 tube clamp" if p.name == "shoulder_plate" else "pan GIM boss"
    return "|".join(f"bore{i}" for i, h in enumerate(p.holes) if h.note == note)


def solve(arm, p, h, design, record=None, *, joined=False):
    print(f"{p.name} {design} at {h} mm", flush=True)
    cfg = arm.frame_study
    body = geometry.solid(p)
    support = fixed(p, body)
    mesh = geometry.mesh(body, h)
    young = cfg.young_5052 if p.stock == arm.arm.bend_sheet else cfg.young_6061
    solver = Elastic(mesh, young / 1e6, cfg.poisson, support)
    cases = frame_loads.cases(arm, p, joined=joined)
    qty = 1
    if p.name == "balance_web":
        qty = 1 if joined else 2
    ports = {
        i: Port(mesh, i, p.holes[i], p.thickness)
        for i in {j for case in cases for j in case.loads}
    }
    metrics = {}
    for case in cases:
        load = solver.load()
        for i, wrench in case.loads.items():
            ports[i].apply(solver, load, wrench)
        row, disp = solver.solve(load)
        stress, vm = solver.stress()
        row.update(stress, applied=asdict(case))
        if p.name == "balance_web":
            row["return_mm"] = ports[4].motion(solver)[:3]
        metrics[case.name] = row
        if record:
            record(
                design,
                p.name,
                support,
                case.name,
                solver.field(disp, vm, p.mass * 1000),
            )
    blank = relief.blank(arm, p)
    return {
        "design": design,
        "mesh_mm": h,
        "tets": mesh.ne,
        "fixture": support,
        "cases": metrics,
        "mass_g": blank.mass * qty * 1000,
        "cut_mm": search.length_mm(blank) * qty,
        "quantity": qty,
        "volume_error": abs(float(solver.volume.sum()) / body.mass - 1),
    }


LIMITS = {"work_Nmm": 1.15, "max_vertex_mm": 1.20, "vm_p95_MPa": 1.20}


def compare(result, base):
    # Compare like-for-like load cases, even if the largest displacement
    # changes from one load to another.
    ratios = {
        key: max(
            case[key] / base["cases"][name][key]
            for name, case in result["cases"].items()
        )
        for key in LIMITS
    }
    result["ratios"] = ratios
    result["passes"] = all(ratios[k] <= v for k, v in LIMITS.items())
    print(
        round(result["mass_g"], 1), [round(v, 3) for v in ratios.values()], flush=True
    )


def check_mesh(high, low):
    high["mesh_change"] = {
        key: max(
            abs(case[key] / high["cases"][label][key] - 1)
            for label, case in low["cases"].items()
        )
        for key in (*LIMITS, "vm_peak_MPa")
    }


def study(arm, p, rec):
    web = p.name == "balance_web"
    coarse, fine = (11, 6) if web else (9, 5)

    def log(design, name, support, case, field):
        travel = {
            "balance_web": 10,
            "balance_plate": 3,
            "turret_side": 0.4,
            "shoulder_plate": 0.002,
        }[name]
        rec.surface(
            f"{name} / {design} / {support} / {case}",
            field,
            1,
            2 if web else 10,
            travel,
            100,
        )

    layouts = {"current": p, **dict(relief.variants(arm, p))}
    screen = {}
    for name, plate in layouts.items():
        low = solve(arm, plate, coarse, name)
        screen[name] = low
        compare(low, screen["current"])
    penalty = {
        name: max((row["ratios"][k] - 1) / (limit - 1) for k, limit in LIMITS.items())
        for name, row in screen.items()
    }
    for name, plate in relief.feedback(p, layouts, penalty):
        low = solve(arm, plate, coarse, name)
        compare(low, screen["current"])
        screen[name] = low
        layouts[name] = plate

    def score(label):
        r = screen[label]
        return (
            max(1, max(r["ratios"][k] / limit for k, limit in LIMITS.items())),
            r["mass_g"],
        )

    shortlist = sorted((name for name in layouts if name != "current"), key=score)[:2]
    refined = {}
    trials = {}
    for name in ["current", *shortlist]:
        plate = layouts[name]
        high = solve(arm, plate, fine, name, log)
        refined[name] = high
        compare(high, refined["current"])
        check_mesh(high, screen[name])
        if name != "current":
            trials[name] = relief.blank(arm, plate)
            high["accepted"] = (
                screen[name]["passes"]
                and high["passes"]
                and max(
                    high["mesh_change"]["work_Nmm"],
                    refined["current"]["mesh_change"]["work_Nmm"],
                )
                <= 0.05
            )
    if web:
        # Treat the pair as one no-slip laminate for a stiffness sensitivity.
        for name, high in refined.items():
            joined = replace(layouts[name], thickness=2 * p.thickness)
            combined = solve(arm, joined, fine, name + "_joined", log, joined=True)
            high["joined"] = combined
            compare(combined, refined["current"]["joined"])
            if name != "current":
                high["accepted"] &= combined["passes"]
    winner = min(
        (name for name, r in refined.items() if r.get("accepted")),
        key=score,
        default=None,
    )
    return {
        "limits": LIMITS,
        "web_mm": 1000 * relief.clearance(arm, p),
        "profiles": {
            name: {
                "holes": [asdict(h) for h in plate.holes[len(p.holes) :]],
                "windows": [asdict(w) for w in plate.windows],
            }
            for name, plate in layouts.items()
        },
        "screen": screen,
        "refined": refined,
        "selected": winner,
    }, trials
