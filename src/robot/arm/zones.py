"""Compare seven regions of the closed benchmark on the simulated arm."""

from dataclasses import dataclass

from robot.arm.fingers import BODIES

# The crank sits on the turret and the four parallel rods span the upper arm.
# Keep the three simulated digits together with the two benchmark fingers.
ZONES = {
    "Base": ("base", "world"),
    "Turret and crank": ("turret", "elbow_flex_crank"),
    "Upper arm and rods": (
        "upper_arm",
        "elbow_flex_rod",
        "elbow_flex_rod2",
        "elbow_flex_rod3",
        "elbow_flex_rod4",
    ),
    "Elbow": ("elbow_hub",),
    "Forearm": ("forearm",),
    "Wrist": ("carrier",),
    "Hand": ("hand", "jaw", "opposite", *BODIES),
}
ZONE = {body: name for name, bodies in ZONES.items() for body in bodies}
# Uniformly spaced stops from the hot minimum to the cool maximum.
PALETTE = ("#ed4424", "#ffac35", "#fff1af", "#56c4c4", "#3545b6")


def color(fraction: float) -> list[int]:
    position = fraction * (len(PALETTE) - 1)
    left = min(int(position), len(PALETTE) - 2)
    a, b = (bytes.fromhex(stop[1:]) for stop in PALETTE[left : left + 2])
    return [round(x + (y - x) * (position - left)) for x, y in zip(a, b, strict=True)]


@dataclass(frozen=True)
class Scale:
    colors: dict[str, list[int]]
    legend: dict


def scale(rows: list[dict], metric: str, pose: str) -> Scale:
    totals = dict.fromkeys(ZONES, 0.0)
    for row in rows:
        if metric == "parts":
            value = 1
        elif metric == "mass":
            value = row["grams"]
        else:
            value = row[pose][("pan", "shoulder", "elbow").index(metric)]
        totals[ZONE[row["body"]]] += value
    low, high = min(totals.values()), max(totals.values())
    colors = {
        body: color((totals[zone] - low) / (high - low) if high > low else 0.5)
        for body, zone in ZONE.items()
    }
    return Scale(colors, {"min": low, "max": high, "palette": PALETTE})
