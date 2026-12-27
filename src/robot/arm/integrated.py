"""Main arm fit study. Use the printed Trio drive with the six-servo wrist and hand.

The neutral bench has +Y up and +Z towards the pinion. Turn the turret
around pan, then clock the lift output half a turn to fold downwards.
All body frames and archived vertices use metres.
"""

from dataclasses import dataclass, replace
from functools import cache
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial.transform import Rotation

from . import bench, mesh, tripod
from .solid import WORLD, Solid
from .split import check
from .trio import assembly, direct
from .trio.drive import Drive
from .trio.layout import ZERO, D
from .turned import Form

ARCHIVE = Path(__file__).with_name("trio01.npz")
UPRIGHT = np.array([[-1, 0, 0], [0, 0, 1], [0, 1, 0]])
LINK = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]])


def freeze(source: Path, target: Path):
    """Snapshot the approved extended bench, excluding cut stock and reeving."""
    data = {}
    for name, obj in trimesh.load_scene(source).geometry.items():
        if name in ("upper", "forearm", "cord"):
            continue
        data[name] = np.asarray(obj.vertices, dtype=np.float32)
        data[name + "_faces"] = np.asarray(obj.faces, dtype=np.int32)
        data[name + "_color"] = obj.visual.main_color[:3]
    np.savez_compressed(target, **data)


@cache
def archive():
    with np.load(ARCHIVE, allow_pickle=False) as data:
        return dict(data)


@dataclass
class Component:
    name: str
    at: tuple
    mass: float
    tensor: np.ndarray
    visual: mesh.Mesh
    sheet = None


def component(name, matrix, shift, mass, density, *, data=None):
    if data is None:
        data = archive()
    obj = trimesh.Trimesh(
        data[name] @ matrix.T + shift, data[name + "_faces"], process=False
    )
    obj.density = mass / obj.volume if mass else density
    surface = mesh.Mesh(
        name,
        tuple(data[name + "_color"] / 255),
        obj.vertices.astype("f"),
        data[name + "_faces"],
        obj.vertex_normals.astype("f"),
        obj.volume,
    )
    return Component(
        name, tuple(obj.center_mass), obj.mass, obj.moment_inertia, surface
    )


def visuals(arm, items):
    return [s.visual for s in items if isinstance(s, Component)] + mesh.meshes(
        arm, [s for s in items if not isinstance(s, Component)]
    )


def drive(arm):
    t = arm.trio
    return Drive(
        t.pitch_radius,
        standoff=t.rotor_standoff,
        outlet_length=t.outlet,
        span=1000 * arm.links["upper_arm"].length,
    )


def route(arm, fold):
    """Cord in the upper link frame at a fold in degrees."""
    return assembly.route(drive(arm), (fold - ZERO) / 360) @ LINK.T / 1000


def relocate(part, shift):
    shift = np.asarray(shift)
    kwargs = {}
    if isinstance(part, Form):
        kwargs["sections"] = tuple(
            replace(s, origin=tuple(s.origin + shift)) for s in part.sections
        )
    elif part.sheet:
        raise ValueError("Unexpected sheet in the carrier")
    return replace(
        part,
        at=tuple(part.at + shift),
        cross_holes=tuple(
            (x + shift[0], z + shift[2], r) for x, z, r in part.cross_holes
        ),
        **kwargs,
    )


def add_balance(arm, bodies):
    """Use the same prints and hardware in CAD and Newton. Lump half a coil at each pin."""
    p = arm.trio.direct
    spring = direct.STOCK.extensions[p.part]
    for group, name, shape in [*direct.prints(arm), *direct.hardware(p)]:
        printed = name.startswith(("bracket", "collar"))
        material = arm.materials["petg" if printed else "steel"]
        obj = assembly.mesh(shape)
        if group == "turret":
            obj.apply_translation([0, 0, arm.trio.height])
        obj.apply_scale(0.001)
        obj.density = material.density * (arm.trio.print_fraction if printed else 1)
        mass = obj.mass
        if name.startswith("anchor") and not name.endswith("nut"):
            mass += spring.mass / 2
        surface = mesh.colored_surface(name, material.color, shape.scale(0.001))
        if group == "turret":
            surface.vertices[:, 2] += arm.trio.height / 1000
        bodies[group].append(
            Component(name, tuple(obj.center_mass), mass, obj.moment_inertia, surface)
        )


def assemble(arm, closed=False, attached=True):
    bodies, hinges = tripod.assembly(arm, closed, attached=attached)
    t = arm.trio
    d = drive(arm)
    height = d.fore_offset / 1000
    shift = t.bank_shift / 1000
    pan = -(archive()["table"][:, 1].min().item()) - t.height / 1000
    positions = {
        "shoulder_pan": (0, 0, pan),
        "shoulder_lift": (0, 0, t.height / 1000),
        "bank_roll": (shift, 0, height),
        "forearm_roll": (0, 0, height),
    }
    hinges = [
        replace(
            h,
            at=positions.get(h.name, h.at),
            range=(0, 0) if h.name == "forearm_roll" else h.range,
        )
        for h in hinges
    ]
    bodies["turret"] = []
    bodies["upper_arm"] = []
    bodies["elbow_hub"] = [
        relocate(s, (shift, 0, height - arm.split.height))
        for s in bodies["elbow_hub"]
        if s.name.startswith(
            ("carrier_", "damper_stator", "reader_bracket", "bank_encoder")
        )
    ]
    bodies["bank"] = [s for s in bodies["bank"] if s.name != "closed_strike"]
    bodies["forearm"] = [
        s
        for s in bodies["forearm"]
        if not s.name.startswith(("socket_", "torque_tube", "spring_hub"))
    ]
    base = []
    density = arm.materials["petg"].density * t.print_fraction
    for name in archive():
        if name.endswith(("_faces", "_color")):
            continue
        mass = None
        rho = density
        if name.endswith(" motor"):
            mass = bench.MOTOR.mass
        elif name == "drum":
            mass = t.printed_rotor / 1000
        elif name == "support":
            mass = t.fork_mass / 1000
        elif name.startswith("bearing"):
            mass = t.bearing_mass / 1000
        elif name.startswith(("shaft", "shim")):
            rho = arm.materials["steel"].density
        if name.startswith(("pan ", "table")):
            base.append(
                component(name, UPRIGHT, [0, 0, pan + t.height / 1000], mass, rho)
            )
        elif name in ("turret", "lift motor", "elbow motor") or name.endswith(
            (" encoder", " bridge")
        ):
            bodies["turret"].append(
                component(name, UPRIGHT, [0, 0, t.height / 1000], mass, rho)
            )
        else:
            rotating = name == "drum" or name.startswith("bearing")
            body = "elbow_hub" if rotating else "upper_arm"
            x = -D if rotating else 0 if name in ("lift", "pinion") else d.span - D
            bodies[body].append(component(name, LINK, [x / 1000, 0, 0], mass, rho))

    tube = arm.tube

    def stock(body, start, end, z):
        if end <= start:
            raise ValueError("Tube seats cross")
        r = tube.outer / 2
        bodies[body].append(
            Solid(
                body + "_stock",
                "tube",
                (r, r - tube.wall, end - start),
                ((end + start) / 2, 0, z),
                "x",
                tube.material,
                arm.materials[tube.material].density,
            )
        )

    stock("upper_arm", t.seat / 1000, (d.span - t.support_seat) / 1000, t.offset / 1000)
    stock("forearm", t.fore_seat / 1000, tube.length - arm.split.rear, 0)
    add_balance(arm, bodies)
    return bodies, hinges, base


FORK = ARCHIVE.with_name("fork02.stl")


def installed_fork(arm):
    """Frozen fit print. Axle at XY zero and alignment land on the bed."""
    obj = trimesh.load_mesh(FORK)
    obj.apply_translation([0, 0, -arm.trio.fork_flat])
    return component(
        "support",
        LINK,
        [arm.links["upper_arm"].length, 0, 0],
        None,
        arm.materials["petg"].density * arm.trio.print_fraction,
        data={
            "support": obj.vertices / 1000,
            "support_faces": obj.faces.astype("i"),
            "support_color": archive()["support_color"],
        },
    )


def cad_assembly(arm):
    """Install the selected shoulder and fork for CAD. Preserve Newton's reference."""
    bodies, hinges, base = assemble(arm)
    with np.load(ARCHIVE.with_name("lift01.npz"), allow_pickle=False) as data:
        lift = component(
            "lift",
            LINK,
            np.zeros(3),
            None,
            arm.materials["petg"].density * arm.trio.print_fraction,
            data=data,
        )
    replacements = {"lift": lift, "support": installed_fork(arm)}
    bodies["upper_arm"] = [
        replacements.get(part.name, part) for part in bodies["upper_arm"]
    ]
    return bodies, hinges, base


def painted(obj, color):
    # glTF baseColorFactor uses linear light. SolidCraft appearances use sRGB.
    rgb = np.asarray(color[:3])
    linear = np.where(rgb <= 0.04045, rgb / 12.92, ((rgb + 0.055) / 1.055) ** 2.4)
    alpha = color[3] if len(color) > 3 else 1.0
    material = trimesh.visual.material.PBRMaterial(
        baseColorFactor=np.r_[linear, alpha],
        alphaMode="BLEND" if alpha < 1 else "OPAQUE",
        metallicFactor=0,
        roughnessFactor=0.7,
    )
    obj.visual = trimesh.visual.TextureVisuals(material=material)


def scene(arm, lift, fold):
    from .paddle import installed

    bodies, hinges, base = cad_assembly(arm)
    wraps = {
        key: mesh.colored_surface(key, color, shape)
        for _, key, shape, _, color in installed.returns(arm.ribbed.s, arm.ribbed.pinch)
    }
    frames = check.frames(arm, hinges, lift, fold)
    result = trimesh.Scene()

    def add(key, obj, color):
        painted(obj, color)
        # Z-up Newton to Y-up glTF
        obj.vertices = obj.vertices[:, [0, 2, 1]] * [1, 1, -1]
        result.add_geometry(obj, geom_name=key, node_name=key)

    for name, items in {WORLD: base, **bodies}.items():
        origin, rot = frames[name]
        for i, s in enumerate(visuals(arm, items)):
            s = wraps.get(s.material, s)
            v = s.vertices
            if s.material == "pinion":
                v = Rotation.from_euler("y", 2 * fold, degrees=True).apply(v)
            obj = trimesh.Trimesh(rot.apply(v) + origin, s.indices)
            add(f"{name}-{i}-{s.material}", obj, (*s.color, s.opacity))
    origin, rot = frames["upper_arm"]
    cord = assembly.cord_mesh(
        rot.apply(route(arm, fold)) + origin, drive(arm).cord / 1000
    )
    add("elbow tendon", cord, [1, 0.78, 0.18, 1])
    origin, rot = frames["turret"]
    wire = direct.STOCK.extensions[arm.trio.direct.part].wire
    for i, path in enumerate(direct.coils(arm, np.radians(lift))):
        add(
            f"lift spring {i}",
            direct.wire_mesh(rot.apply(path) + origin, wire),
            [0.1, 0.7, 0.85, 1],
        )
    return result


def export(arm, path):
    """Portable mesh assembly for inspection, never a fabrication release."""
    path.parent.mkdir(parents=True, exist_ok=True)
    path = path.with_suffix(".glb")
    scene(arm, *arm.trio.preview_pose).export(path)
    print(f"{path} · Trio 01 fit study, forearm roll parked. HOLD fabrication.")
