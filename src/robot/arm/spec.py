"""The arm's specification: arm.toml's schema as dataclasses, a strict loader,
and the kinematic chain. SI units except joint ranges in degrees and motor
curve data in output rpm.

The TOML is the design; this module says what it may contain. Geometry made
from it lives in parts.py, the compile targets in cad.py and model.py.
"""

import functools
import math
import tomllib
from dataclasses import dataclass, is_dataclass, replace
from itertools import pairwise
from pathlib import Path
from types import UnionType
from typing import Any, get_args, get_origin, get_type_hints

DEFAULT = Path(__file__).with_name("arm.toml")
Vec = tuple[float, float, float]


class SpecError(ValueError):
    pass


@dataclass(frozen=True)
class Material:
    density: float  # kg/m³
    color: str


@dataclass(frozen=True)
class Tube:
    outer: float
    wall: float
    crush_gap: float
    length: float
    material: str


@dataclass(frozen=True)
class Motor:
    peak: float  # N·m at the output; a servo's stall torque
    continuous: float  # N·m it holds without overheating
    part: str  # the catalog motor: its mass, body and mount patterns
    rotor: float = 0.0  # kg·m², its rotor's inertia seen at the output
    servo_speed: float | None = None  # rad/s, no load
    torque_curve: tuple[tuple[float, float], ...] = ()  # output rpm, N·m
    driver: str | None = None
    voltage: float | None = None
    max_rpm: float | None = None  # published maximum, not a curve sample

    def __post_init__(self) -> None:
        curve = self.torque_curve
        if not curve:
            if self.servo_speed is None or not 0 < self.servo_speed < math.inf:
                raise SpecError(f"{self.part}: expected servo_speed or torque_curve")
            return
        if self.servo_speed is not None:
            raise SpecError(f"{self.part}: choose servo_speed or torque_curve")
        if len(curve) < 2 or curve[0] != (0, self.peak) or curve[-1][1] != 0:
            raise SpecError(f"{self.part}: torque_curve must span stall to no load")
        for (rpm, torque), (next_rpm, next_torque) in pairwise(curve):
            if not (rpm < next_rpm < math.inf and torque > next_torque):
                raise SpecError(
                    f"{self.part}: torque_curve needs rising rpm and falling torque"
                )
        if self.max_rpm is not None and curve[-1][0] > self.max_rpm:
            raise SpecError(f"{self.part}: torque_curve exceeds max_rpm")

    @property
    def speed(self) -> float:
        """Simulated no-load speed in rad/s at the output."""
        if self.servo_speed is not None:
            return self.servo_speed
        return self.torque_curve[-1][0] * math.tau / 60


@dataclass(frozen=True)
class Part:
    """A solid on a link: a motor by name, or a box, centred `at` in the link frame.

    A motor's `at` is the centre of its output face and `axis` the direction
    the output points, "-y" for the negative way; a box servo's horn lies along
    `axis` with its length along x."""

    at: Vec
    motor: str | None = None
    box: Vec | None = None
    axis: str = "x"
    material: str | None = None
    mass: float | None = None  # overrides the material's density


HUB_KINDS = ("shoulder", "elbow", "yoke", "socket", "fork")


@dataclass(frozen=True)
class Hub:
    """What a link ends in at `x`, its joint axis along y there (hubs.py):
    `shoulder` the lift clamp and journal; `elbow` two fixed ears
    carrying the axle; `yoke` two ears with bearings; `socket` the rolling tube and drive; `fork` the elbow hub's ears and core."""

    x: float
    kind: str


@dataclass(frozen=True)
class Link:
    end: Vec = (0.0, 0.0, 0.0)  # where the next joint sits, in the link frame
    tube: bool = False  # the standard tube runs along +x between the hubs
    cut: float = (
        0.0  # this link's tube length when cut from stock; 0 keeps the stock length
    )
    hubs: tuple[Hub, ...] = ()
    parts: tuple[Part, ...] = ()
    # How the simulator draws the tube, 1 solid; less shows what runs inside it.
    opacity: float = 1.0

    @property
    def length(self) -> float:
        return math.hypot(*self.end)


@dataclass(frozen=True)
class Drive:
    """A push-pull rod parallelogram: the motor two links up turns a crank on
    the previous joint's axis, a rod parallel to the link between carries the
    motion to a lug behind this joint's pivot, 1:1 at every angle. The rod's
    plane follows from the elbow pin stack (hubs.Layout)."""

    crank: float  # crank and lug radius
    crank_min: float  # minimum shoulder lift minus flexion, degrees
    rod: tuple[float, float]  # tube outer and inner diameter
    engagement: float  # male thread inside each tube end
    phase: float
    bridge: float
    bridge_radius: float
    bridge_angles: tuple[float, float, float]
    face_offset: float
    journals: tuple[tuple[str, int], ...]
    crank_discs: tuple[tuple[str, int], ...]
    crank_stacks: tuple[tuple[float, float], tuple[float, float]]
    fork_stacks: tuple[tuple[float, float], tuple[float, float]]
    fork_bolts: tuple[float, float]
    material: str = "carbon"
    rod_grade: str = ""  # stock grade for purchasing

    @property
    def pins(self) -> tuple[tuple[float, float], ...]:
        """Crank and fork holes in the x,z plane, inner then outer."""
        a = math.radians(self.phase)
        x, z = -self.crank * math.cos(a), self.crank * math.sin(a)
        return (x, z), (z, -x)

    def arms(self, fold: float) -> tuple[float, ...]:
        """Signed moment arms in pin order, metres, two sides per phase."""
        return tuple(
            z * math.cos(fold) - x * math.sin(fold)
            for x, z in self.pins
            for _ in range(2)
        )


@dataclass(frozen=True)
class Joint:
    name: str  # as the dashboard and limiter know it
    link: str  # the link it moves
    axis: Vec  # in the parent link's frame
    range: tuple[float, float]  # degrees
    motor: str
    ratio: float = 1.0  # actuator turns per joint turn
    series: bool = False  # behind a series spring, driven by a tendon
    coupled: str | None = None  # this joint's tendon also wraps that joint's axis
    drive: Drive | None = None  # driven remotely through a rod parallelogram

    @property
    def centre(self) -> float:
        return math.radians(sum(self.range) / 2)


@dataclass(frozen=True)
class General:
    axle_gap: float
    first_bolt: float
    web_sheet: str
    payload_radius: float
    shoulder_height: float
    turret_width: float
    turret_fillet: float
    sink: float  # counterbore depth on the elbow crank
    head_clearance: float  # diameter in the lift strap
    elbow_span: float
    elbow_groove: float
    elbow_tool: float
    elbow_tip: float
    elbow_reach: float
    clamp_sleeve: float
    core_sleeve: float
    cut_allowance: float
    bracket: float  # tube end to the pivot axis at an ear or yoke hub
    clamp: float  # how far a hub reaches into the tube, three bolts along it
    socket: float  # elbow axis to the forearm tube's start
    lift_anchor: float
    anchor: float  # crank spring radius
    anchor_angle: float
    post: float  # its post height b above the pivot
    sheet: str  # the catalog sheet every flat part is cut from
    bend_sheet: str  # the one for bent parts
    edge: float  # hole centre to the edge of a plate wrapped round its holes
    series_stiffness: float
    roll_bearings: tuple[float, float]
    roll_core: tuple[float, float]
    roll_face: float
    roll_above: bool
    roll_tab: float
    roll_fit: float
    plug_layers: int
    plug_gap: float
    roll_shims: tuple[float, float]
    roll_tie: float
    roll_pack: float
    roll_relief: float
    roll_stub: bool
    roll_stop: float
    roll_efficiency: float
    servo_reserve: float
    cad_tolerance: float  # fraction the built volume may differ from the solids' sum
    datum_shaft: bool = (
        False  # historical solid roll with relieved pulley for crank sizing
    )


@dataclass(frozen=True)
class Claw:
    """Shared hand and finger dimensions and mass estimates."""

    hand_mass: float
    finger_mass: float
    width: float
    housing: Vec
    housing_start: float
    cheek: float
    pivot: float
    pin: float
    offset: float
    shoulder: tuple[float, float]
    nose: float
    rail: float
    rib: float
    windows: int
    slope: float
    fillet: float
    teeth: int
    groove: float


@dataclass(frozen=True)
class Spring:
    """Identical coils on parallel lines: one at `lane`, one more at each twin lane.

    Every lane has its own eye, sheaves and line, so the group acts as one
    spring of `count` times the stock rate and initial tension.
    """

    lane: float
    minimum: float
    maximum: float
    part: str
    cable: float
    study_rate: float | None = None
    twins: tuple[float, ...] = ()

    @functools.cached_property
    def stock(self):
        from robot.arm import catalog

        return catalog.load().extensions[self.part]

    @property
    def count(self) -> int:
        return 1 + len(self.twins)

    @property
    def lanes(self) -> tuple[float, ...]:
        return (self.lane, *self.twins)

    @property
    def rate(self):
        if self.study_rate is not None:
            return self.study_rate
        return self.stock.rate * self.count

    @property
    def initial(self):
        return self.stock.initial * self.count

    @property
    def max_load(self):
        return self.stock.max_load * self.count

    @property
    def mass(self):
        return self.stock.mass * self.count

    @property
    def free(self):
        return self.stock.free

    @property
    def outer(self):
        return self.stock.outer

    def high_pull(self, length: float) -> float:
        """Short, stiff catalog corner for the whole group at nominal initial tension."""
        return self.count * self.stock.high_pull(length)


@dataclass(frozen=True)
class Balance:
    lift_eye: float
    trial_scales: tuple[float, ...]
    trial_cable_step: float
    trial_guide_step: float
    trial_gap: float
    rear: float
    guide_offset: float
    washer: float
    rpm: float
    trim_window: float
    trim_speed: float
    trim_deadband: float
    trim_slope: float
    pulley: float
    cable_radius: float
    spring_back: float
    eye_height: float
    return_height: float
    support_gap: float
    screw_length: float
    beam_depth: float
    rail_ties: tuple[float, float]
    beam_width: float
    carriage_mass: float
    crank_reference: tuple[float, float]
    lift_reference: tuple[float, float]
    lift: Spring
    crank: Spring


@dataclass(frozen=True)
class Frame:
    base_half: float
    pan_rise: float
    rail_length: float
    brace_x: float
    foot_y: float
    foot_height: float
    angle_sheet: str
    angle_width: float
    angle_height: float
    angle_length: float
    web_front: float
    web_knee: float
    windows: tuple[tuple[tuple[float, float], ...], ...]


@dataclass(frozen=True)
class Stops:
    pan: tuple[float, float]
    lift: tuple[float, float]
    elbow: tuple[float, float]
    hand_guide: tuple[float, float]
    crank: tuple[float, float]
    elbow_pad: float
    pad: float
    compression: float
    stiffness: float
    damping: float


@dataclass(frozen=True)
class Rear:
    """Dimensions for the optional through-tube CAD study."""

    span: float
    offset: float
    tail: float
    station: float
    bearings: tuple[float, float]
    belt_x: float
    tie: float
    tab: float
    collar_width: float
    drum_radius: float
    drum_width: float
    drum_mass: float
    guide: tuple[float, float]
    mockups: tuple[Part, ...] = ()
    active: bool = False


@dataclass(frozen=True)
class Tendon:
    offset: float
    stroke: float
    span: float
    pitch: float
    line: float
    preload: float
    counts: int
    seat_fit: float


@dataclass(frozen=True)
class Cradle:
    floor: float
    wall: float
    fit: float
    rim: float
    drum_gap: float
    anchor: tuple[float, float, float]
    boss: float
    cap: float
    roof: float
    slot_fit: float
    driver: float
    socket: float


@dataclass(frozen=True)
class BankMount:
    sheet: str
    diameter: float
    outlet: float
    clamp: tuple[float, float, float, float]
    slot: float
    tube_fit: float


@dataclass(frozen=True)
class IdlerGuide:
    board: tuple[float, float]  # OD and ID
    seat_diameter: float
    seat_clearance: float
    hall_offset: float
    alignment: float
    travel: float
    preload: float
    drum_radius: float
    axle_height: float
    key: tuple[float, float]
    corner: float
    play: float
    relief: float
    land: float
    lower: float
    tip: float
    stop_height: float
    slot_play: float
    magnet: tuple[float, float]
    connector: tuple[float, float, float]
    friction: float
    offset: float
    tension: float


@dataclass(frozen=True)
class Bank:
    cradle: Cradle
    guide: IdlerGuide
    mount: BankMount
    enabled: bool
    pitches: tuple[float, ...]
    pitch_range: tuple[float, float]
    pull: float
    setback: float
    radial_reserve: float
    print_fraction: float
    pcb_density: float
    magnet_density: float
    extras: float
    idler: float
    exit_radius: float
    bore: float

    @property
    def count(self) -> int:
        return len(self.pitches)


@dataclass(frozen=True)
class WideWrist:
    pitch: float
    side: float
    exponent: float
    radius: float
    seat: float
    rim: float
    top: Vec
    lower: Vec
    bar_span: Vec
    relief: Vec
    reader_offset: Vec
    spanner: float
    flare: float
    shell: float
    housing: float
    loop_clock: float
    loop_bias: float
    loop_lead: float
    loop_ratio: float


@dataclass(frozen=True)
class Tripod:
    tilt: float
    guide: float
    anchor: float
    radius: float
    eye: float
    rim: float
    drum_width: float
    clearance: float
    pretension: float
    finger_range: tuple[float, float]
    finger_radius: float
    plate: float
    web: float
    fan: float
    cord_bend: float
    flange: float
    pulley_offset: float
    pulley_width: float
    pulley_lip: float
    pulley_wall: float
    foot_bend: float
    neutral_factor: float
    pulley_pin: float
    pin_land: float
    ferrule_depth: float
    guide_radius: float
    brace_pad: float
    brace_radius: float
    collar_length: float
    collar_wall: float
    collar_split: float
    collar_ear: float
    backing: float
    reader_reserve: Vec
    reader_mass: float
    brace_pitch: float
    rotor_station: float
    outlet_angles: Vec
    outlet_depth: Vec
    stop_foot: float
    stop_pitch: float
    loop_clock: Vec
    loop_bias: Vec
    loop_lead: Vec
    loop_ratio: Vec
    flare: float
    bell_radius: float
    bell_depth: float
    bell_inlet: float
    line_bore: float
    key_seat: float
    key_offset: float
    spoke_root: float
    knot: tuple[float, float]
    nut_land: float
    nut_depth: float
    web_eye: float
    palm_eye: float
    lower_gap: float
    neck: float
    waist: float
    pattern: float
    stand: float
    adapter: float
    key_projection: float
    tab: float
    tab_y: float
    link_od: float
    link_length: float
    link_open: Vec
    link_mass: float
    pigtail: float
    nipple: tuple[float, float]
    cheek: float
    flex_width: float
    flex_depth: float
    toe_depth: float
    flex_young: float
    root_end: float
    shaft: float
    dog: float
    wire_density: float
    liner: float
    running: float
    board: Vec
    board_mass: float
    magnet: tuple[float, float]
    gap: float
    mcu: Vec
    mcu_mass: float
    housing: float
    housing_od: float
    housing_density: float
    bend: float
    socket: float
    socket_od: float
    fittings_mass: float
    test_torque: float
    friction: float
    return_force: float
    wide: WideWrist | None = None

    @property
    def axis_limits(self) -> tuple[float, float]:
        """Maximum pitch and deviation in degrees at zero cross-axis travel."""
        return self.tilt, self.wide.side if self.wide else self.tilt


@dataclass(frozen=True)
class ForkStudy:
    young: float
    poisson: float
    side_force: float
    heavy_share: float
    web: float
    min_radius: float
    gauges: tuple[str, ...]


@dataclass(frozen=True)
class LiftStudy:
    spans: tuple[float, ...]
    rises: tuple[float, ...]
    clearance: float
    fleet_limit: float


@dataclass(frozen=True)
class FrameStudy:
    young_5052: float
    young_6061: float
    poisson: float
    side_force: float
    web: float
    bend_clearance: float


@dataclass(frozen=True)
class Compact:
    enabled: bool
    belt_x: float
    offset: float
    servo_face: float
    pad: float
    wall: float
    tower: float
    bolts: tuple[float, float]
    travel: float
    lead: Vec
    nose: float
    plate: float
    rim: float
    flange_radius: float
    driver: float
    lash: float
    arm: float
    vane: float
    installed: float
    window: float
    flex: tuple[float, float]
    land: float
    sensor_radius: float
    reader: Vec
    read_gap: float
    pilot: float
    capture: float
    collar: tuple[float, float]
    friction: float
    load_reach: float
    pretension: float


@dataclass(frozen=True)
class RibbedFinger:
    depth: tuple[float, float]
    skin: float
    web: float
    count: int
    lean: float
    rounding: float
    guide: float
    seat: float
    window: tuple[float, float]


@dataclass(frozen=True)
class Paddle:
    ribs: RibbedFinger
    advance: float
    compare: float
    catch_mass: float
    catch_speed: float
    sweep: tuple[float, ...]
    spread: float
    close: tuple[float, float]
    drum: float
    rail: float
    heel: float
    lateral: Vec
    flex: Vec
    shoulder: float
    pad_start: float
    skin: float
    cup: Vec
    rise: float
    membrane: float
    roll: float
    seat: float
    sag: float
    return_band: tuple[float, float]
    lever: tuple[float, float]
    wrap: float
    blocked: float
    modulus: float


@dataclass(frozen=True)
class FingerTrial:
    mean: float
    single: tuple[float, float]
    paired: tuple[float, float]
    bay: float
    boss: float
    cheek: float
    lane: float
    guide: tuple[float, float]
    post: float
    stop: float
    dowel: float
    cap: float
    anchor: float


@dataclass(frozen=True)
class Fingers:
    splay_guide: float
    curl_range: tuple[float, float]
    link_open: Vec
    plate: float
    material: str
    bearing: float
    window: tuple[float, float]
    outlet_mid: Vec
    station: float
    lane: float
    proximal: float
    distal: float
    radius: float
    core: float
    wall: float
    relief: float
    pin: float
    knuckle: float
    ear: float
    barrel: float
    bend: float
    limit: float
    splay: float
    curl_splay: float
    release_open: float
    setback: float
    tail: float
    rib: float
    strut: float
    flare: float
    cheek: float
    fillet: float
    preload: float
    pair_preload: float
    gradient: float
    compression: float
    rate: float
    synchronizer: float
    damping: float
    contact: float
    extras: float
    seat: float
    pocket: float
    coil: float
    wire: float
    modulus: float
    sample: tuple[float, float]
    return_od: float
    return_wire: float
    return_turns: float
    pad_loss: float

    @property
    def offset(self):
        """Pin separation for tangent caps at the nominal pinch."""
        return self.radius + self.distal * math.sin(math.radians(self.bend))


@dataclass(frozen=True)
class Capstan:
    pinion: float
    drum: float
    plane: float
    lift_span: float
    lift_index: float
    lift_washer: float
    lift_shim: str
    lift_outer: str
    width: float
    pitch: float
    groove_radius: float
    depth: float
    wraps: int
    cord: float
    preload: float
    friction: float
    ea: float
    track: float
    cheek: float
    rim: str
    lead: float
    efficiency: float
    screw_radius: float
    stroke: float
    anchor: float
    allowance: float
    window: float
    window_radius: float
    hub_diameter: float
    bore: float
    guide_lip: float
    brace_span: float
    bearing_pitch: float
    return_discs: int
    journal_length: float
    adapter: str


@dataclass(frozen=True)
class Counterweight:
    load_reserve: float
    preload: float
    channel: float
    lane: float
    width: float
    radius: float
    rim: float
    journal: float
    bore: float
    eye_lane: float
    flange: str
    lift_eye: float
    elbow_eye: float
    phase: float
    posts: tuple[float, float]
    cables: tuple[float, float]
    parts: tuple[str, str]  # catalog extension springs, lift then forearm
    twins: tuple[tuple[float, ...], tuple[float, ...]]  # extra coil lanes per group
    bias: tuple[float, float]  # kg at the pinch each group's line is fitted to


@dataclass(frozen=True)
class ShoulderBox:
    upright: Vec
    bridge: str
    mount_back: float
    rows: tuple[float, float]
    margin: float
    sleeves: tuple[float, float]
    fit: float
    back: float
    top: float
    bottom: float
    eye: float
    shaft: float
    land: float
    running: float
    rib: str
    spine: float


@dataclass(frozen=True)
class Tension:
    motor_x: tuple[float, float]
    shaft_radius: float
    sleeve_radius: float
    fit: float
    park: float
    sleeve_back: float
    overlap: float
    socket: float
    web: float
    guide_back: float
    trim: tuple[float, float]
    stopper: float
    shim_step: float


@dataclass(frozen=True)
class Split:
    tension: Tension
    shaft: tuple[float, float]
    shear_modulus: float
    bearing: str
    bearing_pitch: float
    exit_land: float
    web_relief: tuple[float, float]
    slot_travel: float
    drive_setback: float
    nose_depth: float
    head_space: float
    journal_layers: int
    return_layers: int
    bank_shift: float
    first_tie: float
    rail_diameter: float
    shoulder: ShoulderBox
    counterweight: Counterweight
    height: float
    range: tuple[float, float]
    command: tuple[float, float]
    guide: tuple[float, float]
    pitch: float
    lift: float
    guided_lifts: tuple[float, float]
    crank_min: float
    cable_gap: float
    stagger: float
    stub: float
    rear: float
    closed_face: Vec
    landing: float
    backing: float
    pinion: float
    centres: float
    lane: float
    lip: float
    reserve: float
    roll_limit: float
    spindle: float
    pull: float
    case_inner: float
    winder_gap: float
    winder_width: float
    flange_offsets: tuple[float, float]
    mount_radius: float
    sensor_box: Vec
    sensor_centre: tuple[float, float]
    sensor_bolts: tuple[float, float]
    sensor_mass: float
    line_compliance: float
    minimum_tension: float
    takeup_reserve: float
    bearing_shift: float
    race: str
    sleeve_gap: float
    race_land: float
    spoke_width: float
    encoder_ring: Vec
    encoder_mass: float
    reader_mass: float
    read_gap: float
    reader_size: Vec
    oil_gap: float
    oil_band: tuple[float, float]
    oil_viscosity: float
    bank_drag: float
    bank_friction: float
    friction_speed: float
    wire_rate: float
    bank_delay: float
    bank_travel: float
    foot_width: float
    keeper_od: float
    keepers: tuple[float, float]
    wall: float
    collar: float
    allowance: float
    inlet: float
    housing: float
    top: Vec
    bars: Vec
    lower: Vec
    sheave: float
    wheel_width: float
    wheel_lip: float
    axle: float
    seam: float
    splay_extension: float
    throat: Vec
    clock: float
    bias: float
    relief: tuple[float, float]
    enabled: bool = False


@dataclass(frozen=True)
class CameraSocket:
    flat: float
    barrel: float
    ear: float
    vent: float
    coupons: tuple[float, ...]
    seat: float
    stop: float
    base: float
    width: float
    top: float
    bolt_height: float
    slit: float
    allowance: float
    nut_play: float
    hand_start: Vec
    hand_end: Vec
    depth_start: Vec
    depth_end: Vec


@dataclass(frozen=True)
class Vision:
    socket: CameraSocket
    yaw: float
    bows: tuple[Vec, Vec, Vec]
    focus: tuple[float, ...]
    working: float
    patch: float
    approach: float
    stations: tuple[Vec, ...]
    station: int
    web: float
    rib: float
    pad: float
    lead_od: float
    lead_length: float
    loop_extra: float
    wrist_tie: Vec
    elbow_tie: Vec
    upper_tie: Vec


@dataclass(frozen=True)
class DirectLift:
    part: str
    radius: float
    post: float
    lane: float
    shoulder: float
    jaw: float
    gap: float
    web: tuple[float, float]
    land: float
    play: float
    boss: float
    heel: float
    root: float
    flange: float
    cheek: float
    collar_width: float
    collar_station: float
    rail: float
    split: float
    clamp_pitch: float
    clamp_depth: float
    clamp_screw: float
    hook: float


@dataclass(frozen=True)
class Trio:
    direct: DirectLift
    preview_pose: tuple[float, float]
    bank_shift: float
    printed_rotor: float
    fork_mass: float
    bearing_mass: float
    print_fraction: float
    outlet: float
    pitch_radius: float
    print_volume: tuple[int, int, int]
    waist: float
    waist_radius: float
    work_ratio: float
    rotor_mass_limit: float
    rotor_split: float
    rotor_relief: float
    rotor_design_fill: float
    rotor_standoff: float
    rotor_fold: float
    rotor_lane: float
    rotor_half_width: float
    nut_slot_width: float
    nut_slot_height: float
    nut_roof: float
    rotor_cord: float
    rotor_lead: float
    rotor_groove: float
    rotor_bend: float
    rotor_eye: float
    rotor_blend: float
    rotor_targets: tuple[float, ...]
    rotor_meshes: tuple[float, ...]
    rotor_pitch: float
    rotor_member_radius: float
    rotor_filter: float
    rotor_steps: int
    rotor_sharpen: tuple[float, ...]
    rotor_walls: int
    rotor_width: float
    rotor_skins: int
    rotor_layer: float
    rotor_infill: float
    rotor_density: float
    rotor_z_ratio: float
    rotor_shear_ratio: float
    rotor_gyroid_power: float
    rotor_wall_trials: tuple[int, ...]
    rotor_min_infill: float
    rotor_drive_weight: float
    web_fraction: float
    web_land: float
    web_smooth: float
    web_peak_ratio: float
    web_filter: float
    web_round: float
    web_edge: float
    support_seat: float
    fork_lip: float
    fork_throat: float
    lift_grid_margin: Vec
    turret_grid_margin: Vec
    lift_targets: tuple[float, ...]
    turret_targets: tuple[float, ...]
    lift_pitch: float
    turret_pitch: float
    turret_meshes: tuple[float, ...]
    fork_targets: tuple[float, ...]
    fork_gap: float
    fork_flat: float
    fork_land: tuple[float, float]
    fork_space: tuple[float, float]
    fork_fractions: tuple[float, ...]
    fork_pitch: float
    fork_root_band: float
    fork_checks: tuple[float, ...]
    extension: float
    track_limit: float
    base_depth: float
    lead: float
    slip_target: float
    rim_width: float
    groove_wall: float
    pinion_back: float
    fork_wall: float
    blend: float
    roundover: float
    web: float
    radii: tuple[float, ...]
    seat: float
    fore_seat: float
    offset: float
    socket: float
    wall: float
    face_spacing: float
    height: float
    cheek_radius: float
    clearance: float
    young: float
    poisson: float
    pretension: float
    gravity: float
    torque: float

    @property
    def rim_low(self) -> float:
        return -self.rim_width / 2

    @property
    def rim_high(self) -> float:
        return self.rim_width / 2

    @property
    def lift_face(self) -> float:
        return -self.face_spacing / 2

    @property
    def drive_face(self) -> float:
        return self.face_spacing / 2


@dataclass(frozen=True)
class EncoderFixture:
    seat: float
    shoes: tuple[float, ...]
    clearance: float
    lateral: float
    window_radius: float
    rim: float
    ear: float
    toe: float
    cap: float
    cushion: float
    bolt: float
    rail_width: float
    rib: float
    shelf: float
    stop: float
    lead: float


@dataclass(frozen=True)
class Arm:
    encoder_fixture: EncoderFixture
    trio: Trio
    vision: Vision
    split: Split
    capstan: Capstan
    paddle: Paddle
    finger_trial: FingerTrial
    fingers: Fingers
    compact: Compact
    lift_study: LiftStudy
    frame_study: FrameStudy
    fork_study: ForkStudy
    tripod: Tripod
    wide_wrist: WideWrist
    rear: Rear
    bank: Bank
    tendon: Tendon
    frame: Frame
    stops: Stops
    balance: Balance
    arm: General
    claw: Claw
    materials: dict[str, Material]
    tube: Tube
    motors: dict[str, Motor]
    links: dict[str, Link]
    joints: tuple[Joint, ...]
    integrated: bool = False
    linkage_reference: bool = False  # archived rod clearance and spring studies

    def __post_init__(self) -> None:
        if self.arm.roll_stub and self.bank.enabled:
            raise SpecError("stock roll stub blocks the bank outlet")
        if self.arm.datum_shaft and self.bank.enabled:
            raise SpecError("solid datum shaft blocks the bank outlet")
        c = self.capstan
        if not self.linkage_reference and (
            c.pinion <= 0
            or c.wraps < 0
            or not math.isclose(c.drum, 2 * c.pinion)
            or any(
                not math.isclose(
                    j.ratio,
                    1
                    if self.integrated and j.name == "shoulder_lift"
                    else c.drum / c.pinion,
                )
                for j in self.joints[1:3]
            )
        ):
            raise SpecError("unexpected lift or elbow reduction")
        names = [joint.name for joint in self.joints]
        if len(set(names)) != len(names):
            raise SpecError("joint names repeat")
        for joint in self.joints:
            for what, table in (("link", self.links), ("motor", self.motors)):
                if getattr(joint, what) not in table:
                    raise SpecError(
                        f"{joint.name}: unknown {what} {getattr(joint, what)}"
                    )
            if joint.coupled and joint.coupled not in names:
                raise SpecError(
                    f"{joint.name}: coupled to unknown joint {joint.coupled}"
                )
            if joint.drive and self.joints.index(joint) < 2:
                raise SpecError(f"{joint.name}: a rod drive needs two joints before it")
        for name, link in self.links.items():
            for hub in link.hubs:
                if hub.kind not in HUB_KINDS:
                    raise SpecError(f"{name}: unknown hub kind {hub.kind}")
            if link.tube and len(link.hubs) != 2:
                raise SpecError(f"{name}: a tube link needs a hub at each end")

    @property
    def inner_drive(self):
        return self.hollow and self.compact.enabled

    @property
    def hollow(self):
        """Keep the same roll joint when weighing the arm without the bank."""
        return not (self.rear.active or self.arm.roll_stub or self.arm.datum_shaft)

    @functools.cached_property
    def ribbed(self):
        from robot.arm.paddle.ribbed import Fin, Study

        return Fin(Study(self))

    @functools.cached_property
    def bank_model(self):
        """The six stations share the rolling forearm datum."""
        from robot.arm.bank.fixed import Fixed

        return Fixed(self)

    @property
    def index(self) -> dict[str, int]:
        return {joint.name: i for i, joint in enumerate(self.joints)}

    def link_of(self, joint: Joint) -> Link:
        return self.links[joint.link]

    @property
    def drive(self) -> Drive:
        return next(j.drive for j in self.joints if j.drive)

    def claw_hinge(self, sign: int) -> Vec:
        return (self.links["hand"].length, sign * self.claw.offset, 0.0)

    @property
    def claw_tip(self) -> Vec:
        return (self.links["jaw"].length, -self.claw.offset, 0.0)

    @property
    def reach(self) -> float:
        """Shoulder axis to fingertips with every link stretched along +x."""
        return sum(self.link_of(joint).end[0] for joint in self.joints[1:])

    @property
    def jaw_open(self) -> float:
        """Travel of one finger in radians, half the included angle."""
        return math.radians(self.joints[-1].range[1]) / 2


def _build(hint: Any, value: Any, where: str) -> Any:
    """`value` from the TOML as `hint`, refusing unknown keys and wrong types."""
    origin, args = get_origin(hint), get_args(hint)
    if origin is UnionType:  # X | None: TOML has no null, so build the X
        return _build(next(a for a in args if a is not type(None)), value, where)
    if is_dataclass(hint):
        if not isinstance(value, dict):
            raise SpecError(f"{where}: expected a table")
        hints = get_type_hints(hint)
        for key in value:
            if key not in hints:
                raise SpecError(f"{where}: unknown key {key}")
        cls: Any = hint  # pyright sees a DataclassInstance, not the class
        try:
            return cls(
                **{k: _build(hints[k], v, f"{where}.{k}") for k, v in value.items()}
            )
        except TypeError as error:  # a required field missing
            raise SpecError(f"{where}: {error}") from None
    if origin is dict and isinstance(value, dict):
        return {k: _build(args[1], v, f"{where}.{k}") for k, v in value.items()}
    if origin is tuple and isinstance(value, list):
        if args[-1] is Ellipsis:
            return tuple(
                _build(args[0], v, f"{where}[{i}]") for i, v in enumerate(value)
            )
        if len(args) != len(value):
            raise SpecError(f"{where}: expected {len(args)} values, got {len(value)}")
        return tuple(
            _build(a, v, f"{where}[{i}]") for i, (a, v) in enumerate(zip(args, value))
        )
    if (
        hint is float
        and isinstance(value, (int, float))
        and not isinstance(value, bool)
    ):
        return float(value)
    if hint is int and isinstance(value, int) and not isinstance(value, bool):
        return value
    if hint in (str, bool) and isinstance(value, hint):
        return value
    raise SpecError(
        f"{where}: expected {getattr(hint, '__name__', hint)}, got {value!r}"
    )


def linkage(arm: Arm) -> Arm:
    """Original one-to-one transmission, for historical fit studies only."""
    return replace(
        arm,
        linkage_reference=True,
        frame=replace(arm.frame, pan_rise=0.0),
        joints=tuple(
            replace(j, ratio=1) if j.name in ("shoulder_lift", "elbow_flex") else j
            for j in arm.joints
        ),
    )


@functools.cache
def load(path: Path = DEFAULT, *, wide: bool = True, split: bool = False) -> Arm:
    """Use the wide wrist for the six-line arm. Keep the 45° study reproducible."""
    with path.open("rb") as file:
        arm = _build(Arm, tomllib.load(file), path.name)
    if split:
        from robot.arm.split.layout import configure

        if not wide:
            raise SpecError("split requires wide wrist")
        arm = configure(arm)
    if not wide:
        return arm
    w = arm.wide_wrist
    t = arm.tripod
    return replace(
        arm,
        tripod=replace(
            t,
            tilt=w.pitch,
            radius=w.radius,
            rim=w.rim,
            key_seat=w.seat,
            wide=w,
            housing=w.housing,
            loop_clock=(*t.loop_clock[:2], w.loop_clock),
            loop_bias=(*t.loop_bias[:2], w.loop_bias),
            loop_ratio=(*t.loop_ratio[:2], w.loop_ratio),
            loop_lead=(*t.loop_lead[:2], w.loop_lead),
        ),
    )


def active() -> Arm:
    """Shared sim and CAD selection. Standalone studies keep their own baseline."""
    arm = load(split=True)
    joints = tuple(
        replace(j, ratio=1) if j.name == "shoulder_lift" else j for j in arm.joints
    )
    return replace(arm, integrated=True, joints=joints)
