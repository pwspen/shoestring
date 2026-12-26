"""Find the stiffest feasible print for each reconstructed rotor."""

from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, replace
from math import floor

from . import rotor
from .layout import P


def fit_infill(layers, profile, limit, minimum):
    """At fixed walls, mass is affine and stiffness increases with infill."""
    core = layers.estimate(profile)["core"]
    solid = layers.volume * profile.density / 1000
    fill = 1 if not core else min(1, (limit / solid - (1 - core)) / core)
    percent = floor(100 * fill + 1e-9)
    while percent >= 100 * minimum and percent > 0:
        fitted = replace(profile, infill=percent / 100)
        if layers.estimate(fitted)["grams"] <= limit:
            return fitted
        percent -= 1
    return None


def fit_print(study, part, row, layers, pitches, reference):
    if reason := rotor.print_rejection(row["print"]):
        raise ValueError(reason)
    h = min(pitches)
    profiles = []
    for walls in P.rotor_wall_trials:
        candidate = fit_infill(
            layers,
            replace(study.material, walls=walls),
            P.rotor_mass_limit,
            P.rotor_min_infill,
        )
        if candidate:
            profiles.append(candidate)

    if not profiles:
        raise ValueError("No print inside rotor mass limit")
    grid = study.mesh(part, h)

    def solve(profile):
        cases = grid.assess(study.reversals, layers.stiffness(grid, profile))
        trial = {
            "walls": profile.walls,
            "infill": profile.infill,
            "pitch": h,
            "cases": cases,
            **layers.estimate(profile),
        }
        return trial

    with ThreadPoolExecutor(max_workers=2) as pool:
        trials = list(pool.map(solve, profiles))
    row["trials"] = trials
    # Retest in descending finer-grid stiffness order. A failed coarse
    # stress or compliance check must pass selection to the next print.
    coarse = {}
    for trial in sorted(
        trials,
        key=lambda t: rotor.operating_score(
            {"meshes": {str(h): t["cases"]}}, reference
        ),
    ):
        profile = replace(study.material, walls=trial["walls"], infill=trial["infill"])
        row.update(profile=asdict(profile), grams=trial["grams"], core=trial["core"])
        meshes = {str(h): trial["cases"]}
        for pitch in pitches:
            if pitch == h:
                continue
            if pitch not in coarse:
                coarse[pitch] = study.mesh(part, pitch)
            other = coarse[pitch]
            meshes[str(pitch)] = other.assess(
                study.reversals, layers.stiffness(other, profile)
            )
        row["meshes"] = meshes
        trial["reject"] = rotor.qualify(row, reference)
        if not trial["reject"]:
            return
    raise ValueError("No passing print inside rotor mass limit")
