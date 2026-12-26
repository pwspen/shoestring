"""Install the selected optics once, in the links that carry their inertia."""

from dataclasses import dataclass, field, replace
from functools import lru_cache

import manifold3d as mf
import numpy as np
import trimesh

from robot.arm import catalog, grasp
from robot.arm.turned import Form
from robot.arm.vision import mounts
from robot.arm.vision.mounts import X


def references(arm, bodies, hinges, pinch=None):
    """Closed pinch in hand axes and the original screw seats in forearm axes."""
    if pinch is None:
        digits = [h for h in hinges if h.name in grasp.AXES]
        q = grasp.Drive(arm).pose(0, 0, 0)
        at, r = grasp.transforms(digits, q)["thumb"]
        pinch = at + r.apply(grasp.tip(arm.fingers))
    return pinch, [
        np.array(p.at) - p.size[1] / 2 * X
        for p in bodies["forearm"]
        if p.name.startswith("wrist_station0_") and p.name.endswith("_head")
    ]


def extend_screws(bodies, web):
    """Sandwich the feet under four existing heads. Hold nut and thread end fixed."""
    for link, prefixes in (
        ("hand", ("mount0_", "mount1_")),
        ("forearm", ("wrist_station0_",)),
    ):
        group = bodies[link]
        for i, p in enumerate(group):
            if not p.name.startswith(prefixes):
                continue
            if p.name.endswith("_head"):
                group[i] = replace(p, at=tuple(p.at + web * X))
            elif p.name.endswith("_shank"):
                radius, length, _ = p.size
                group[i] = replace(
                    p, at=tuple(p.at + web / 2 * X), size=(radius, length + web, 0)
                )


@dataclass(frozen=True, kw_only=True)
class CameraPart(Form):
    """Keep the solid in link axes, including all off-diagonal moments."""

    surface: mf.Manifold
    moments: tuple
    frame: tuple = field(compare=False)

    def commands(self, body, origin, mm):
        from robot.arm.vision.profiles import profiles

        for i, profile in enumerate(profiles(self)):
            yield from profile.commands(f"{body} {i + 1}", body, origin, mm)

    @property
    def geometry(self):
        return self.surface

    @property
    def tensor(self):
        return self.moments


@lru_cache(maxsize=128)
def properties(shape):
    data = shape.to_mesh64()
    return trimesh.Trimesh(
        data.vert_properties[:, :3], data.tri_verts, process=False
    ).mass_properties


def part(name, shape, material, density, frame):
    props = properties(shape)
    lo, hi = np.array(shape.bounding_box()).reshape(2, 3)
    return CameraPart(
        name,
        "box",
        tuple(hi - lo),
        tuple(props.center_mass),
        "x",
        material,
        density,
        printed=material == "petg",
        surface=shape,
        frame=frame,
        moments=tuple(map(tuple, props.inertia * density)),
    )


@lru_cache(maxsize=16)
def ears(shape):
    return tuple(shape.decompose())


def components(arm, cam, prefix):
    """Distribute each weighed module over its envelope once, without its cable."""
    c = catalog.load().cameras
    module = {
        "case": "acetal",
        "ears": "aluminium",
        "emitter": "optics",
        "receiver": "optics",
        "board": "pcb",
        "plug": "alumina",
        "barrel": "acetal",
        "glass": "optics",
    }
    mass = c.depth_mass if cam.lead is None else c.module_mass
    density = mass / sum(m.volume() for key, m in cam.shapes() if key in module)
    for key, m in cam.shapes():
        if key == "USB envelope":
            continue  # removable plug, screened with the flexible lead
        if key in module:
            material, rho = module[key], density
        else:
            material = {"tube": "carbon", "bond": "urethane", "socket": "petg"}.get(
                key.split()[-1], "steel"
            )
            rho = arm.materials[material].density
        name = prefix + key.replace(" ", "_")
        frame = cam.pair, tuple(cam.axis)
        if key == "ears":
            for i, ear in enumerate(ears(m)):
                yield part(f"{name}_{i}", ear, material, rho, frame)
        else:
            yield part(name, m, material, rho, frame)


def fit(arm, bodies, hinges, *, pinch=None):
    v = arm.vision
    pinch, heads = references(arm, bodies, hinges, pinch)
    extend_screws(bodies, v.web)
    for side, sign in (("upper", 1), ("lower", -1)):
        cam = mounts.uvc(arm, pinch, sign, v.working)
        bodies["hand"].extend(components(arm, cam, f"uvc_{side}_"))
    depth = mounts.depth(arm, pinch, v.stations[v.station], heads)
    bodies["forearm"].extend(components(arm, depth, "a010_"))
