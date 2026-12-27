"""Bought parts: catalog.toml's schema, a strict loader, and the small sums a
design makes with them (which stock length fits a stack, what a bearing seat
is cut at, what a bolt weighs). The arm's own numbers stay in arm.toml; this
file knows nothing about the arm.
"""

import csv
import functools
import math
import tomllib
from dataclasses import dataclass, field
from itertools import pairwise
from pathlib import Path

from robot.arm.spec import SpecError, _build

DEFAULT = Path(__file__).with_name("catalog.toml")


@dataclass(frozen=True)
class Bearing:
    bore: float
    outer: float
    width: float
    flange: float
    mass: float
    static_load: float
    inner_land: float = 0.0  # estimated usable outside diameter at the face
    shield_bore: float = 0.0  # inside edge of the rotating shield


@dataclass(frozen=True)
class Circlip:
    shaft: float
    thickness: float
    thickness_minus: float
    groove: float
    width: float
    min_land: float
    lug: float
    lug_angles: tuple[float, float]
    band: float
    eye: float
    mass: float


@dataclass(frozen=True)
class Bolt:
    diameter: float
    pitch: float
    head: tuple[float, float]  # diameter, height
    nut: tuple[float, float]  # across flats, height
    nyloc: float  # a nyloc nut's height
    thin_nut: float  # a jam nut's
    washer: tuple[float, float]  # outer diameter, thickness
    clearance: float
    tap_drill: float
    lengths: tuple[float, ...]
    mass_per_metre: float
    head_mass: float
    sunk: bool = False  # a flat head countersunk flush: nothing stands proud

    def mass(self, length: float) -> float:
        return self.head_mass + self.mass_per_metre * length


@dataclass(frozen=True)
class ShoulderBolt:
    shoulder: float
    thread: str  # a key of `bolts`
    thread_length: float
    head: tuple[float, float]
    lengths: tuple[float, ...]  # shoulder lengths
    mass_per_metre: float

    def mass(self, length: float) -> float:
        return self.mass_per_metre * (length + self.thread_length)


@dataclass(frozen=True)
class Spacer:
    bore: float
    outer: float
    lengths: tuple[float, ...]
    material: str


@dataclass(frozen=True)
class Shim:
    bore: float
    outer: float
    thickness: float


@dataclass(frozen=True)
class Pin:
    diameter: float
    lengths: tuple[float, ...]
    mass_per_metre: float


@dataclass(frozen=True)
class RodEnd:
    bore: float
    ball_width: float
    housing_width: float
    housing_outer: float
    thread: str
    centre_to_end: float
    mass: float


@dataclass(frozen=True)
class Sheet:
    thickness: float
    material: str
    bend: bool
    seat_undersize: float
    min_edge: float
    k_factor: float = 0.44


@dataclass(frozen=True)
class HolePattern:
    count: int
    circle: float  # bolt circle diameter
    thread: str
    depth: float


@dataclass(frozen=True)
class Horn:
    teeth: int
    diameter: float
    screw: str


@dataclass(frozen=True)
class Motor:
    mass: float
    housing: tuple[float, float] | None = None  # round: diameter, length
    boss: tuple[float, float] | None = None  # output boss diameter, height
    output_holes: HolePattern | None = None
    output_pins: tuple[float, float] | None = None  # pin circle and diameter
    rear_boss: tuple[float, float] | None = None
    magnet_recess: float | None = None
    post_to_magnet: float | None = None
    encoder_posts: float | None = None  # square pitch, rear face
    housing_holes: HolePattern | None = None
    hollow: bool = False
    body: tuple[float, float, float] | None = None  # a box servo: length, width, height
    horn: Horn | None = None
    shaft_from_end: float | None = None


@dataclass(frozen=True)
class Adjuster:
    mount_spacing: float
    lead: float
    length: float
    diameter: float
    motor: tuple[float, float, float]
    mount_pitch: float
    motor_mass: float
    guide_width: float
    guide_mass: float
    nut_length: float
    end_allowance: float
    efficiency: float
    flange_depth: float
    torque_curve: tuple[tuple[float, float], ...]

    def __post_init__(self) -> None:
        curve = self.torque_curve
        if (
            len(curve) < 2
            or curve[0][0] != 0
            or curve[-1][1] != 0
            or any(
                not (a < b < math.inf and math.inf > x > y)
                for (a, x), (b, y) in pairwise(curve)
            )
        ):
            raise SpecError(
                "adjuster needs rising rpm and falling torque from stall to no load"
            )

    def max_rpm(self, load: float) -> float:
        """Fastest sustainable step rate at this absolute shaft torque."""
        if load >= self.torque_curve[0][1]:
            return 0.0
        for (rpm, torque), (next_rpm, next_torque) in pairwise(self.torque_curve):
            if load >= next_torque:
                fraction = (torque - load) / (torque - next_torque)
                return rpm + fraction * (next_rpm - rpm)
        return self.torque_curve[-1][0]


@dataclass(frozen=True)
class RollStock:
    bore: float
    shaft: float
    block: tuple[float, float, float]
    block_mass: float
    hub: tuple[float, float, float]
    hub_mass: float
    hub_tap_depth: float
    register: tuple[float, float]
    belt: tuple[float, float, float]
    pinion: int
    pinion_part: str
    driven_part: str
    pinion_bore: float
    shaft_bearing: str
    journal_bearing: str
    driven_bore: float
    pinion_face: float
    driven_face: float
    pinion_flange: float
    hub_depth: float
    pinion_hub: float
    driven_hub: float
    jackshaft: float
    servo_offset: float
    shaft_clearance: float
    shim_od: float
    belt_depth: float
    pinion_mass: float
    belt_mass: float
    driven_mass: float
    pack_mass: float


@dataclass(frozen=True)
class InnerDrive:
    pulley_mass: float
    pinion: int
    part: str
    length: float
    flange: float
    shaft: float
    cover: tuple[float, float]
    spline: float
    plug_offset: float
    tooth: tuple[float, float, float]
    bush: tuple[float, float, float]
    magnet: tuple[float, float]
    price_pulley: float
    price_old: float
    price_belt: float


@dataclass(frozen=True)
class SensorSpring:
    free: float
    solid: float
    outer: float
    wire: float
    rate: float
    mass: float = 0.0
    part: str = ""


LBF = 4.4482216152605
INCH = 0.0254


@dataclass(frozen=True)
class HookSpring:
    """McMaster spring steel hook ends, SI units except the USD pack price."""

    outer: float
    free: float
    wire: float
    initial: float
    rate: float
    max_length: float
    max_load: float
    pack: int
    pack_usd: float


@functools.cache
def hook_springs() -> dict[str, HookSpring]:
    """Full source list. Only characterised parts enter the arm sizing sweep."""
    springs = {}
    with DEFAULT.with_name("mcmaster-extension.tsv").open(newline="") as source:
        for row in csv.DictReader(source, delimiter="\t", quoting=csv.QUOTE_NONE):
            part = row["part"]
            if part in springs or not part:
                raise SpecError(f"missing or duplicate hook spring {part}")
            rate, unit = row["rate"].split()
            scale, suffix = {"lbf/in": (INCH, '"'), "lbf/mm": (0.001, " mm")}[unit]
            dims = []
            for field_name in ("outer", "free", "wire", "max_length"):
                value = row[field_name]
                if not value.endswith(suffix):
                    raise SpecError(f"{part}: inconsistent dimension {value}")
                dims.append(float(value.removesuffix(suffix)) * scale)
            outer, free, wire, maximum = dims
            springs[part] = HookSpring(
                outer,
                free,
                wire,
                float(row["initial_lbf"]) * LBF,
                float(rate) * LBF / scale,
                maximum,
                float(row["max_load_lbf"]) * LBF,
                int(row["pack"]),
                float(row["pack_usd"]),
            )
    return springs


@dataclass(frozen=True)
class Extension(HookSpring):
    rate_fraction: float
    free_tolerance: float
    mass: float

    @property
    def rate_tolerance(self) -> float:
        return self.rate * self.rate_fraction

    def high_pull(self, length: float) -> float:
        """Short, stiff catalog corner at nominal initial tension."""
        return self.initial + (self.rate + self.rate_tolerance) * (
            length - self.free + self.free_tolerance
        )


@dataclass(frozen=True)
class Kit:
    """Candidate sizes only. No assumption about pack counts or ownership."""

    sockets: dict[str, tuple[float, ...]] = field(default_factory=dict)
    washers: tuple[str, ...] = ()
    nylocs: tuple[str, ...] = ()
    shims: tuple[str, ...] = ()


@dataclass(frozen=True)
class Cardan:
    hub_od: float
    hub_height: float
    boss_od: float
    flange: float
    pitch: float
    hub_mass: float
    hub_screws: tuple[float, float]
    diameter: float
    flat_depth: float
    lengths: tuple[float, float]
    masses: tuple[float, float]
    outer: float
    length: float
    socket_depth: float
    setback: float
    set_length: float
    knuckle: float
    lug_inner: float
    lug_outer: float
    lug_radius: float
    pin: float
    mass: float


@dataclass(frozen=True)
class WristHardware:
    ball_od: float
    wide_ball_od: float
    ball_bore: float
    eye_od: float
    groove_od: float
    groove_width: float
    pin_length: float


@dataclass(frozen=True)
class Capstan:
    n20: tuple[float, float, float]
    n20_mass: float
    bracket: tuple[float, float, float, float]
    cell: tuple[float, float, float]
    cell_mass: float
    cell_rating: float
    break_load: float
    line_mass: float


@dataclass(frozen=True)
class Extrusion:
    pitch: float
    slot: float
    pocket: float
    lip: float
    depth: float
    kg_per_m: float
    angle: tuple[float, float, float]
    hole_offset: float
    button: tuple[float, float]
    kit_mass: float
    screw_length: float
    flat_head: float
    flat_length: float


@dataclass(frozen=True)
class Cameras:
    tube_od: float
    tube_id: float
    pcb: tuple[float, float, float]
    lens_inset: tuple[float, float]
    barrel: tuple[float, float]
    connector: tuple[float, float, float]
    holes: tuple[tuple[float, float], ...]
    hole_diameter: float
    module_mass: float
    lead_mass: float
    depth_mass: float
    depth: tuple[float, float, float]
    depth_ear: tuple[float, float, float]
    depth_ports: tuple[float, float, float, float]
    depth_range: tuple[float, float]


@dataclass(frozen=True)
class XDriveMini:
    width: float
    depth: float
    height: float
    mass: float
    plate: float
    spacer: float
    encoder: float
    estimates: dict[str, float]


@dataclass(frozen=True)
class Catalog:
    xdrive_mini: XDriveMini
    cameras: Cameras
    extrusion: Extrusion
    capstan: Capstan
    mt6701_pitch: float  # bench breakout mounting square
    wrist: WristHardware
    cardan: Cardan
    kits: dict[str, Kit]
    extensions: dict[str, Extension]
    idler_spring: SensorSpring
    sensor_spring: SensorSpring
    roll: RollStock
    inner_drive: InnerDrive
    roll_spring: SensorSpring
    roll_budget: dict[str, float]
    adjuster: Adjuster
    bearings: dict[str, Bearing]
    elbow_clip: Circlip
    bolts: dict[str, Bolt]
    shoulder_bolts: dict[str, ShoulderBolt]
    spacers: dict[str, Spacer]
    standoffs: dict[str, Spacer]  # threaded both ends; `outer` across corners
    shims: dict[str, Shim]
    pins: dict[str, Pin]
    rod_ends: dict[str, RodEnd]
    sheets: dict[str, Sheet]
    motors: dict[str, Motor]

    def __post_init__(self) -> None:
        for name, kit in self.kits.items():
            for key in (*kit.sockets, *kit.washers, *kit.nylocs):
                if key not in self.bolts or self.bolts[key].sunk:
                    raise SpecError(f"{name}: invalid socket hardware {key}")
            for key in kit.shims:
                if key not in self.shims:
                    raise SpecError(f"{name}: unknown shim {key}")
            for lengths in kit.sockets.values():
                if any(
                    x <= 0 or not math.isclose(round(x * 1000), x * 1000)
                    for x in lengths
                ):
                    raise SpecError(f"{name}: use positive whole mm socket lengths")
        for name, bolt in self.shoulder_bolts.items():
            if bolt.thread not in self.bolts:
                raise SpecError(f"shoulder bolt {name}: unknown thread {bolt.thread}")

    def seat(self, sheet: Sheet, bearing: Bearing) -> float:
        """The diameter a bearing seat is cut at, to be reamed to the outer."""
        return bearing.outer - sheet.seat_undersize


def pick(lengths: tuple[float, ...], needed: float, at_least: bool = True) -> float:
    """The stock length for `needed`: the shortest at or above it, or the
    longest at or below it (a shoulder shorter than its stack, so a nut can
    clamp). Refuses a need outside the stock range."""
    fits = [
        x for x in lengths if (x >= needed - 1e-9 if at_least else x <= needed + 1e-9)
    ]
    if not fits:
        sign = "≥" if at_least else "≤"
        raise SpecError(f"no stock length {sign} {needed * 1000:.1f} mm")
    return min(fits) if at_least else max(fits)


def nearest(lengths: tuple[float, ...], needed: float, within: float) -> float:
    """The stock length closest to `needed`, no further than `within`."""
    best = min(lengths, key=lambda x: abs(x - needed))
    if abs(best - needed) > within:
        raise SpecError(
            f"no stock length within {within * 1000:.1f} mm of {needed * 1000:.2f}"
        )
    return best


@functools.cache
def load(path: Path = DEFAULT) -> Catalog:
    with path.open("rb") as file:
        data = tomllib.load(file)
    stock = hook_springs()
    for part, settings in data["extensions"].items():
        if part not in stock or settings.keys() & vars(stock[part]).keys():
            raise SpecError(f"{part}: missing or overridden McMaster data")
        settings.update(vars(stock[part]))
    return _build(Catalog, data, path.name)
