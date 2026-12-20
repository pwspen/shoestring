"""Compare gauges and screen feasible round cutouts in the production gauge."""

from dataclasses import asdict, replace
from functools import partial

from robot.arm import catalog, hubs
from robot.arm.fea import fork, search

LIMITS = {
    "work_Nmm": 1.15,
    "max_vertex_mm": 1.20,
    "offset_mm": 1.20,
    "skew_mrad": 1.20,
    "vm_p95_MPa": 1.20,
}
MAX_WORK_CHANGE = 0.05


def blanks(arm, cuts):
    arm = replace(arm, linkage_reference=True)
    layout = hubs.layout(arm)
    for tapped in (False, True):
        plate = hubs.fork_sheet(arm, layout, tapped=tapped)
        yield replace(plate, holes=plate.holes + cuts)


def stack(arm, t):
    c = catalog.load()
    layout = hubs.layout(arm)
    grip = 1000 * arm.arm.core_sleeve + t
    bolt = 1000 * layout.core_bolt
    return {
        "grip_mm": grip,
        "bolt_mm": bolt,
        "protrusion_mm": max(0, bolt - grip - t),
        "engagement_mm": min(t, bolt - grip),
        "required_mm": 1500 * c.bolts["m3"].diameter,
        "extra_shim_mm": 1000 * layout.t - t,
        "bearing_overhang_mm": max(0, 1000 * c.bearings["688"].width - t),
    }


def passes(result):
    return all(result["ratios"][k] <= limit for k, limit in LIMITS.items())


def compare(arm, design, stock, cuts, h, base=None, rec=None):
    print(f"{design} at {h:g} mm", flush=True)
    record = partial(rec.log, design) if rec else None
    result = fork.evaluate(arm, stock, cuts, h, record=record)
    result.update(
        design=design,
        envelope=search.envelope(result),
        cuts_mm=[[x.at[0] * 1000, x.at[1] * 1000, x.diameter * 1000] for x in cuts],
        cut_length_mm=sum(search.length_mm(p) for p in blanks(arm, cuts)),
        stack=stack(arm, result["thickness_mm"]),
        loads=[asdict(c) for c in fork.cases(arm, result["thickness_mm"] / 1000)],
    )
    result["ratios"] = search.ratios(result, base or result)
    result["within_limits"] = passes(result)
    print(f"{result['mass_g']:.1f} g, {result['ratios']}", flush=True)
    return result


def sensitivity(coarse, fine):
    change = {}
    for key in ("work_Nmm", "max_vertex_mm", "vm_p95_MPa", "vm_peak_MPa"):
        change[key] = max(
            abs(row[key] / ref[key] - 1)
            for case, rows in coarse["pairs"].items()
            for row, ref in zip(rows, fine["pairs"][case], strict=True)
        )
    return change


def run(arm, count, rec):
    stock = arm.arm.sheet
    domain = search.Domain(arm)
    feedback = min(3, count // 4)
    candidates = domain.candidates(count - feedback)
    coarse = compare(arm, "current", stock, (), 7.0)
    screen = [
        compare(arm, f"trial_{i:02d}", stock, cuts, 7.0, coarse)
        for i, cuts in enumerate(candidates, 1)
    ]
    for cuts in domain.resize(screen, candidates, LIMITS, feedback):
        candidates.append(cuts)
        screen.append(
            compare(arm, f"trial_{len(candidates):02d}", stock, cuts, 7.0, coarse)
        )
    fine = compare(arm, "current", stock, (), 4.0, rec=rec)
    fine["mesh_change"] = sensitivity(coarse, fine)
    refined = [fine]
    for gauge in arm.fork_study.gauges:
        low = compare(arm, gauge, gauge, (), 7.0, coarse)
        high = compare(arm, gauge, gauge, (), 4.0, fine, rec)
        high["mesh_change"] = sensitivity(low, high)
        screen.append(low)
        refined.append(high)

    # Refine the lightest passing options, or the closest misses if necessary.
    def rank(item):
        result, _ = item
        excess = max(result["ratios"][key] / limit for key, limit in LIMITS.items())
        return max(1, excess), result["mass_g"], result["cut_length_mm"]

    shortlist = sorted(
        zip(screen[: len(candidates)], candidates, strict=True), key=rank
    )[:3]
    trials = {}
    for low, cuts in shortlist:
        name = low["design"]
        high = compare(arm, name, stock, cuts, 4.0, fine, rec)
        high["mesh_change"] = sensitivity(low, high)
        high["accepted"] = bool(
            low["within_limits"]
            and high["within_limits"]
            and max(high["mesh_change"]["work_Nmm"], fine["mesh_change"]["work_Nmm"])
            <= MAX_WORK_CHANGE
        )
        refined.append(high)
        trials[name] = cuts
    winner = min(
        (r for r in refined if r.get("accepted")),
        key=lambda r: r["mass_g"],
        default=None,
    )
    return {
        "config": asdict(arm.fork_study),
        "limits": LIMITS,
        "max_work_change": MAX_WORK_CHANGE,
        "coarse": [coarse, *screen],
        "refined": refined,
        "selected": winner["design"] if winner else None,
    }, trials
