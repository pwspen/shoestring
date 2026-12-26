"""Compile the spec to a SolidCraft command script: one component per body
holding its solids, materials with the spec's densities, and as-built
revolute joints named like the spec's (closed loops only for the linkage reference), all
at the zero pose in millimetres. Sheet parts are sketched and extruded with
their real outlines and holes; printed bodies are exported as STL.

The script is a batch for SolidCraft's MCP `batch` tool or `solidcraft-cli
run`, which `build` runs when the CLI is installed and checks against the
body count and volume the script expects (a cut that misses or a join that
doesn't touch leaves the volume wrong with no error). It is regenerated from
arm.toml, never edited: the TOML is the parametric layer. The cut files for
the sheet parts (`write_sheets`) and the bill of materials (`bom`) come
straight from the same solids, no CAD needed.
"""

import json
import shutil
import subprocess
from collections import Counter
from itertools import chain
from pathlib import Path

from robot.arm import balance, catalog, cut_jig, fasteners, hubs, parts, sheet
from robot.arm.spec import Arm, Vec
from robot.arm.turned import Form
from robot.arm.vision.install import CameraPart

BASE = parts.WORLD  # the fixed pan support
# A lime cross on the floor under the base, 1 m out from the base centre each
# way, to judge reach and scale by. Not part of the arm, so not in arm.toml.
FLOOR_LINE = (2.0, 0.01, 0.001)  # length, width, thickness
FLOOR_MATERIAL = ("floor line", "#32cd32", 1.0)  # name, colour, g/cm³
MM = 1000.0


def _mm(v: tuple[float, ...]) -> list[float]:
    # Arc endpoints reconstructed from angles and their tangent lines
    # can straddle a rounding tie by a few ulps. Snap away that noise
    # before rounding to microns so the sketch remains closed.
    return [round(round(x * MM, 9), 3) for x in v]


def _sheet_steps(body: str, placed: sheet.Placed, origin: Vec) -> list[dict]:
    """Sketch the outline and holes on the part's lower face, then extrude."""
    part = placed.sheet
    if placed.plane == "XZ":  # sketch x = X, sketch y = -Z, normal +Y
        offset = origin[1] + placed.offset

        def to_sketch(p: tuple[float, float]) -> list[float]:
            u, v = placed.to_plane(p)
            return _mm((origin[0] + u, -(origin[2] + v)))
    elif placed.plane == "YZ":
        offset = origin[0] + placed.offset

        def to_sketch(p: tuple[float, float]) -> list[float]:
            u, v = placed.to_plane(p)
            return _mm((origin[1] + u, origin[2] + v))
    else:  # XY: sketch x = X, sketch y = Y, normal +Z
        offset = origin[2] + placed.offset

        def to_sketch(p: tuple[float, float]) -> list[float]:
            u, v = placed.to_plane(p)
            return _mm((origin[0] + u, origin[1] + v))

    name = f"{body} sketch"
    steps = [
        {
            "command": "sketch.create",
            "params": {
                "plane": placed.plane,
                "offset": round(offset * MM, 3),
                "name": name,
            },
        }
    ]
    for seg in chain(part.segments(), *(w.segments() for w in part.windows)):
        if seg[0] == "line":
            steps.append(
                {
                    "command": "sketch.line",
                    "params": {"points": [to_sketch(seg[1]), to_sketch(seg[2])]},
                }
            )
        elif seg[0] == "arc":
            _, c, r, a0, a1, mid = seg
            import math

            start = (c[0] + r * math.cos(a0), c[1] + r * math.sin(a0))
            end = (c[0] + r * math.cos(a1), c[1] + r * math.sin(a1))
            first, through, last = map(to_sketch, (start, mid, end))
            # Very shallow blends can round to three collinear points.
            # SolidCraft rejects these. Keep the exact rounded chord instead.
            x, y = first
            cross = (through[0] - x) * (last[1] - y) - (through[1] - y) * (last[0] - x)
            if abs(cross) < 1e-9:
                if first != last:
                    steps.append(
                        {"command": "sketch.line", "params": {"points": [first, last]}}
                    )
                continue
            steps.append(
                {
                    "command": "sketch.arc.three_point",
                    "params": {"start": first, "through": through, "end": last},
                }
            )
        else:
            _, c, r = seg
            steps.append(
                {
                    "command": "sketch.circle.center",
                    "params": {
                        "center": to_sketch(c),
                        "diameter": round(2 * r * MM, 3),
                    },
                }
            )
    for hole in part.holes:
        steps.append(
            {
                "command": "sketch.circle.center",
                "params": {
                    "center": to_sketch(hole.at),
                    "diameter": round(hole.diameter * MM, 3),
                },
            }
        )
    steps.append({"command": "sketch.finish", "params": {}})
    steps.append(
        {
            "command": "solid.extrude",
            "params": {
                "sketch": name,
                "distance": round(part.thickness * MM, 3),
                "operation": "new",
                "name": body,
                "body_name": body,
            },
        }
    )
    return steps


def _solid_steps(body: str, solid: parts.Solid, origin: Vec) -> list[dict]:
    """Primitive steps making `solid` as `body`, in world mm."""
    if isinstance(solid, Form):
        return list(solid.commands(body, origin, _mm))
    if solid.sheet:
        return _sheet_steps(body, solid.sheet, origin)
    centre = parts.add(origin, solid.at)
    common = {"body_name": body, "operation": "new", "name": body}
    axis = parts.AXES[solid.axis]

    def cylinder(radius: float, length: float) -> dict:
        base = list(centre)
        base[axis] -= length / 2
        return {
            "radius": round(radius * MM, 5),
            "height": round(length * MM, 3),
            "base": _mm(tuple(base)),
            "axis": solid.axis.upper(),
        }

    if solid.shape == "box":
        x, y, z = _mm(solid.size)
        params = {"length": x, "width": y, "height": z, "center": _mm(centre)}
        steps = [{"command": "solid.box", "params": params | common}]
        depth = solid.size[1]
        if solid.wall:
            steps.append(
                {
                    "command": "solid.box",
                    "params": params
                    | {
                        "name": f"{body} hollow",
                        "operation": "cut",
                        "targets": [body],
                        "length": x - 2 * solid.wall * MM,
                        "width": y - 2 * solid.wall * MM,
                        "height": z + 2,
                    },
                }
            )
        if solid.end_bores:
            radius, h = solid.end_bores
            for sign in (-1, 1):
                base = parts.add(centre, (0, 0, sign * solid.size[2] / 2))
                steps.append(
                    {
                        "command": "solid.cylinder",
                        "params": {
                            "name": f"{body} socket {sign}",
                            "base": _mm(base),
                            "axis": [0, 0, -sign],
                            "height": round(h * MM, 3),
                            "radius": round(radius * MM, 5),
                            "operation": "cut",
                            "targets": [body],
                        },
                    }
                )
    else:
        outer, inner, length = solid._round
        steps = [
            {"command": "solid.cylinder", "params": cylinder(outer, length) | common}
        ]
        if inner:
            bore = cylinder(inner, length + 0.002)
            bore |= {"operation": "cut", "targets": [body], "name": f"{body} bore"}
            steps.append({"command": "solid.cylinder", "params": bore})
        depth = outer * 2
    for i, (x, z, radius) in enumerate(solid.cross_holes):
        base = parts.add(origin, (x, solid.at[1] - depth / 2 - 0.001, z))
        steps.append(
            {
                "command": "solid.cylinder",
                "params": {
                    "name": f"{body} clamp hole {i}",
                    "base": _mm(base),
                    "axis": "Y",
                    "height": round((depth + 0.002) * MM, 3),
                    "radius": round(radius * MM, 5),
                    "operation": "cut",
                    "targets": [body],
                },
            }
        )
    return steps


def _material(arm: Arm, solid: parts.Solid) -> str:
    """A CAD material per distinct density, so a lump keeps its set mass."""
    nominal = arm.materials[solid.material].density
    if abs(solid.density - nominal) < 1e-6:
        return f"arm {solid.material}"
    return f"arm {solid.material} {solid.density / 1000:.3f}"


def assembly(arm: Arm, *, three_finger=False):
    if three_finger:
        from robot.arm import tripod

        bodies, hinges = tripod.assembly(arm)
        if arm.split.enabled:
            from robot.arm.split import wrist

            for fixed, cord in wrist.cords(arm):
                # A neutral CAD span cannot flex across an assembly joint.
                # Keep the entry and internal sensor segments on the bank.
                if fixed:
                    bodies["bank"].append(cord)
                else:
                    bodies["forearm"].append(cord)
    else:
        bodies, hinges = parts.assembly(arm, closed=True, mounted=True)
    # The bank's patterned bodies are emitted together in script().
    bodies["forearm"] = parts.primitives(bodies["forearm"])
    # Replace the simulator's inertia proxies with the zero-pose envelopes.
    bodies["turret"] = [
        s for s in bodies["turret"] if not s.name.endswith(("_slider", "_eye"))
    ] + [
        s
        for s in hubs.datum_hardware(arm)
        if not arm.split.enabled or s.name.endswith("_spring")
    ]
    return {BASE: hubs.stationary(arm)} | bodies, hinges


def script(arm: Arm, *, three_finger=False) -> dict:
    bodies, hinges = assembly(arm, three_finger=three_finger)
    length, width, thick = FLOOR_LINE
    floor = [
        parts.Solid(
            name,
            "box",
            size,
            (0, 0, -bodies[BASE][0].size[2] - thick / 2),
            "z",
            "",
            0.0,
        )
        for name, size in (
            ("floor x", (length, width, thick)),
            ("floor y", (width, length, thick)),
        )
    ]

    return _components(arm, bodies, hinges, BASE, floor)


def hand_script(arm):
    """Standalone tool for inspection, without the receiver or the forearm bank."""
    from robot.arm import fingers

    bodies, hinges = {"hand": []}, []
    fingers.install(arm, bodies, hinges)
    return _components(arm, bodies, hinges, "hand", [], appearances=True)


def component_origins(hinges, root):
    # Where each body's frame sits at the zero pose: along the tree's hinges.
    origins: dict[str, Vec] = {root: (0.0, 0.0, 0.0)}
    for h in hinges:
        if not h.closes:
            at, child_at = origins[h.parent], h.child_at
            origins[h.child] = tuple(at[k] + h.at[k] - child_at[k] for k in range(3))  # type: ignore[assignment]

    return origins


def joint_steps(hinges, origins):
    steps = []
    # Joints at the zero pose first, limits after: a limit that excludes zero
    # moves the part, and a loop must be closed before anything moves.
    for h in hinges:
        point = tuple(origins[h.parent][k] + h.at[k] for k in range(3))
        at = {"occurrence": f"{h.child}:1", "point": _mm(point), "z": list(h.axis)}
        params = {
            "type": "revolute",
            "a": h.parent,
            "b": h.child,
            "at": at,
            "name": h.name,
        }
        steps.append({"command": "joint.as_built", "params": params})
    for h in hinges:
        if h.range:
            params = {"joint": h.name, "min": h.range[0], "max": h.range[1]}
            steps.append({"command": "joint.limits", "params": params})

    for h in hinges:
        if h.follows:
            params = {"a": h.follows, "b": h.name, "ratio": 1}
            steps.append({"command": "joint.motion_link", "params": params})

    return steps


def _components(arm, bodies, hinges, root, floor, *, appearances=False):
    origins = component_origins(hinges, root)
    steps: list[dict] = []
    materials: dict[str, tuple[str, float]] = {}  # name: (colour, g/cm³)
    assigned: dict[str, list[tuple[str, str]]] = {}  # component: [(body, material)]
    printed: list[str] = []
    volume = 0.0
    for component, solids in bodies.items():
        assigned[component] = []
        for solid in solids:
            body = f"{component}.{solid.name}"
            steps += _solid_steps(body, solid, origins[component])
            if solid.name.endswith("_capstan_pinion"):
                from robot.arm import capstan

                cut = list(capstan.pinion_commands(arm))[-1]
                params = cut["params"]
                centre = _mm(parts.add(origins[component], solid.at))
                centre[1] -= params["height"] / 2
                params.update(
                    axis="Y", base=centre, targets=[body], name=body + " groove"
                )
                steps.append(cut)
                volume -= capstan.groove_volume(arm.capstan)
            material = _material(arm, solid)
            materials[material] = (
                arm.materials[solid.material].color,
                round(solid.density / 1000, 4),
            )
            assigned[component].append((body, material))
            volume += solid.volume
            # Split exports the original socket meshes. Never print the
            # simplified profiles used in the editable command script.
            if solid.printed and not isinstance(solid, CameraPart):
                printed.append(body)
    if arm.bank.enabled and not arm.split.enabled and "forearm" in bodies:
        bank = arm.bank_model
        commands, _ = bank.cad(_mm(origins["forearm"]))
        steps.extend(commands)
        for body, material, color, density in bank.cad_materials():
            materials[material] = (color, density)
            assigned["forearm"].append((body, material))
        printed.extend(part.name for part in bank.prints)
        volume += bank.volume_mm3 / MM**3
    if floor:
        name, color, density = FLOOR_MATERIAL
        materials[name] = (color, density)
    for solid in floor:
        body = f"{BASE}.{solid.name}"
        steps += _solid_steps(body, solid, origins[BASE])
        assigned[BASE].append((body, name))
        volume += solid.volume
    if not appearances:
        for name, (color, density) in sorted(materials.items()):
            params = {"name": name, "density_g_cm3": density, "color": color}
            steps.insert(0, {"command": "material.create", "params": params})

    for component, named in assigned.items():
        steps.append(
            {
                "command": "component.create",
                "params": {"name": component, "activate": False},
            }
        )
        for material in sorted({m for _, m in named}):
            bodies_of = [b for b, m in named if m == material]
            if appearances:
                steps.append(
                    {
                        "command": "appearance.assign",
                        "params": {
                            "bodies": bodies_of,
                            "color": materials[material][0],
                        },
                    }
                )
                continue
            steps.append(
                {
                    "command": "material.assign",
                    "params": {"bodies": bodies_of, "material": material},
                }
            )
        members = [b for b, _ in named]
        steps.append(
            {
                "command": "component.move_bodies",
                "params": {"bodies": members, "component": component},
            }
        )

    steps.extend(joint_steps(hinges, origins))
    expect = {
        "volume_mm3": round(volume * MM**3, 1),
        "bodies": sum(map(len, assigned.values())),
    }
    return {"commands": steps, "expect": expect, "printed": printed}


def write(arm: Arm, path: Path, *, three_finger=False) -> dict:
    """Write the script to `path`; running it saves the design the GUI opens
    beside it, as `.sc`, and the printed bodies as STL under `prints/`."""
    path.parent.mkdir(parents=True, exist_ok=True)
    out = script(arm, three_finger=three_finger)
    if not arm.linkage_reference:
        from robot.arm.capstan import pinion_commands

        commands = list(pinion_commands(arm))
        if not arm.split.enabled:
            commands.append(
                {
                    "command": "material.assign",
                    "params": {"bodies": ["Capstan"], "material": "Aluminum"},
                }
            )
        for ext in ("step", "stl"):
            commands.append(
                {
                    "command": f"file.export_{ext}",
                    "params": {
                        "path": str(path.resolve().with_name(f"pinion.{ext}")),
                        "bodies": ["Capstan"],
                    },
                }
            )
        path.with_name("pinion.json").write_text(
            json.dumps({"commands": commands}, indent=1) + "\n"
        )
    folder = path.resolve().parent
    (folder / "prints").mkdir(parents=True, exist_ok=True)  # the export won't
    for body in out.pop("printed"):
        stl = str(folder / "prints" / (body.replace(".", "_") + ".stl"))
        out["commands"].append(
            {"command": "file.export_stl", "params": {"path": stl, "bodies": [body]}}
        )
    design = str(folder / path.with_suffix(".sc").name)
    save = {"path": design, "overwrite": True}
    out["commands"].append({"command": "file.save_as", "params": save})
    path.write_text(json.dumps(out, indent=1) + "\n")
    return out["expect"]


CLI = "solidcraft-cli"


class BuildError(Exception):
    """The CLI failed, or what it built differs from what the script expects."""


def measured(output: str) -> dict:
    """The body count and total volume in what `solidcraft-cli run` prints,
    the `measure` JSON (`body_count` and `total.volume_mm3`, or the bodies
    summed), in `expect`'s shape."""
    start = output.find("{")
    if start < 0:
        raise BuildError(f"{CLI} printed no measurements:\n{output.strip()}")
    try:
        report, _ = json.JSONDecoder().raw_decode(output[start:])
    except json.JSONDecodeError as error:
        raise BuildError(f"{CLI} printed unreadable measurements: {error}") from None
    bodies = report.get("bodies") or []
    total = report.get("total") or {}
    volume = total.get("volume_mm3")
    if volume is None:
        volume = sum(body.get("volume_mm3") or 0.0 for body in bodies)
    return {
        "bodies": report.get("body_count", len(bodies)),
        "volume_mm3": float(volume),
    }


def verify(expect: dict, found: dict, tolerance: float) -> list[str]:
    """How the build differs from the script's expectations; empty when it
    matches: the same body count, and the volume within `tolerance` of it."""
    problems = []
    if found["bodies"] != expect["bodies"]:
        problems.append(f"{found['bodies']} bodies, expected {expect['bodies']}")
    drift = abs(found["volume_mm3"] - expect["volume_mm3"]) / expect["volume_mm3"]
    if drift > tolerance:
        problems.append(
            f"{found['volume_mm3']:.0f} mm³, expected {expect['volume_mm3']:.0f}"
            f" ({drift:.2%} off, {tolerance:.2%} allowed)"
        )
    return problems


def build(path: Path, expect: dict, tolerance: float) -> dict | None:
    """Run the script at `path` with the CLI, which saves the design and the
    STLs the script names, and check the result against `expect`. None when
    the CLI isn't installed; BuildError when the run fails or doesn't match."""
    if shutil.which(CLI) is None:
        return None
    run = subprocess.run(
        [CLI, "run", str(path)], check=False, capture_output=True, text=True
    )
    if run.returncode:
        raise BuildError(
            f"{CLI} run {path} failed ({run.returncode}):\n"
            + (run.stderr.strip() or run.stdout.strip())
        )
    found = measured(run.stdout)
    if problems := verify(expect, found, tolerance):
        raise BuildError(
            f"{path.with_suffix('.sc')} doesn't match {path}: "
            + "; ".join(problems)
            + ". Look for a cut that missed or a join that didn't touch."
        )
    return found


def write_sheets(arm: Arm, folder: Path) -> list[Path]:
    """One DXF per sheet part, the assembly's and the tooling's."""
    folder.mkdir(parents=True, exist_ok=True)
    written = []
    for name, (_, part) in parts.sheets(arm).items():
        if part.part_of:  # cut as its bent parent's flat pattern, below
            continue
        written.append(folder / f"{name}.dxf")
        written[-1].write_text(sheet.dxf(part))
    if arm.bank.enabled:
        written.append(folder / "HOLD_forearm_plate.dxf")
        written[-1].write_text(sheet.dxf(arm.bank_model.plate))
    for part in hubs.tooling(arm):
        written.append(folder / f"{part.name}.dxf")
        written[-1].write_text(sheet.dxf(part))
    # A repeat export to an existing cut folder must retire the old stop blanks.
    for name in (
        *(
            ("roll_strap", "roll_back", "roll_front")
            if arm.inner_drive
            else ("roll_plate",)
        ),
        "pan_dog",
        "pan_block",
        "lift_chock",
        *(
            (
                "ground",
                "crank",
                "crank_ring",
                "crank_disc",
                "crank_disc_al6061_0p8mm",
                "ring",
                "lift_journal",
                "lift_journal_al6061_4mm",
                "lift_journal_al6061_0p8mm",
            )
            if not arm.linkage_reference
            else ()
        ),
        *([] if arm.linkage_reference else ["turret_u"]),
        "crank_chock",
        "crank_angle",
        "elbow_dog",
    ):
        old = folder / f"{name}.dxf"
        if old.is_file():
            retired = old.with_suffix(".dxf.retired")
            if retired.exists():
                raise FileExistsError(
                    f"Cannot retire {old} without overwriting {retired}"
                )
            old.rename(retired)
    return written


def _elbow_notes(arm: Arm) -> str:
    if not arm.linkage_reference:
        return "**HOLD elbow.** Source a stock pre-grooved axle or equivalent retained pin. Check bearing seats with laser coupons. No custom shaft machining."
    s, c = hubs.elbow_stack(arm), catalog.load()
    clip, b = c.elbow_clip, c.bearings["688"]
    shim = c.shims["elbow"]
    return (
        "**HOLD elbow fabrication and ordering.** In mm, "
        f"match ream Ø{b.bore * MM:g} H7 fixed ears and finish Ø{b.outer * MM:g} H7 fork seats. "
        f"Centre the shaft ({arm.arm.elbow_span * MM:g} mm overall). "
        f"Turn two Ø{clip.groove * MM:g} × {clip.width * MM:g} grooves, "
        f"outer walls ±{arm.arm.elbow_groove * MM:g} from centre, {s.land * MM:g} end lands. "
        f"Fit Ø{shim.bore * MM:g} × Ø{shim.outer * MM:g} × {shim.thickness * MM:g} shims. "
        f"Nominal total endplay {s.play * MM:g} ({s.thin_play * MM:g} with thin clips), "
        f"groove exposure margin {s.insertion * MM:g} per side. "
        f"Assumed radial margins {s.shim_margin * MM:g} to inner race edge and {s.tool_gap * MM:g} to plier envelope. "
        "Verify fits, shield clearance, ring seating, retention and removal per hardware/elbow.md."
    )


def bom(arm: Arm) -> str:
    """The bill of materials as Markdown: sheet parts to cut, parts to buy."""
    lines = [
        "# Bill of materials",
        "",
        "Generated from arm.toml by `uv run main cad`.",
        "",
    ]
    if not arm.linkage_reference:
        from robot.arm.capstan import report

        lines.extend(report(arm))
        lines.append("")
    if arm.bank.enabled and arm.bank.count == 6:
        lines.extend(
            [
                "This purchase BOM uses the two-finger claw. See [fastener targets](fasteners.md) for the three-finger study and kit comparison.",
                "",
            ]
        )
    lines.append(
        "**HOLD powered testing.** Pan, lift and elbow limits are virtual only. "
        "Design and verify mechanical overtravel protection before use. Use elbow_jig at the elbow end.\n"
    )
    if arm.bank.enabled:
        model = arm.bank_model
        b = model.layout.bank
        diameters = ", ".join(f"{p * MM:g}" for p in b.pitches)
        lines.append(
            f"**HOLD rear tendon bank.** {b.count} STS3215 stations, Ø{model.clearance_diameter * MM:g} × {model.pack.length * MM:g} mm. "
            f"Drum pitches in order (mm) {diameters}."
        )
        lines.append(
            f"Fixed servos, {b.count} moving idlers with {model.spring.part} springs and one annular Hall PCB. See hardware/bank.md and forearm/fit.md."
        )
        lines.extend(
            [
                "Mid-stroke mass and inertia included in the forearm. Verify the tube clamp, annular drive and tendon routing before ordering. Excluded from purchase quantities.",
                "",
            ]
        )
    lines += [
        "**HOLD frame fabrication.** Verify interfaces, spring ratings and clearances in hardware/balance.md before ordering.",
        "",
        "## Balance spring screen",
        "",
        "Static estimates. High pull uses short free length and high rate at nominal initial tension with the unadjusted cable. For an overload, extra line returns the peak to nominal. Measure each spring and adjust the cable and stops before use. Confirm hook clearance and fatigue life.",
        "",
        "| McMaster | Guides (mm) | Eye spacing (mm) | Pull (N) | High pull (N) | Extra line (mm) | Catalog max (mm / N) |",
        "|---|---|---|---|---|---|---|",
    ]
    for spring, low, high in balance.stock_ranges(arm):
        if (
            not (arm.linkage_reference or arm.split.enabled)
            and spring == arm.balance.crank
        ):
            continue
        stock = spring.stock
        corner = spring.high_pull(high.length)
        extra = balance.cable_allowance(
            spring,
            low,
            high,
            free=stock.free - stock.free_tolerance,
            initial=spring.initial,
            rate=spring.count * (stock.rate + stock.rate_tolerance),
        )
        warning = " **OVER LIMIT**" if corner > spring.max_load else ""
        part = f"{spring.count} × {spring.part}" if spring.count > 1 else spring.part
        lines.append(
            f"| {part} | {spring.minimum * MM:g}–{spring.maximum * MM:g} | "
            f"{low.length * MM:.1f}–{high.length * MM:.1f} | {low.tension:.1f}–{high.tension:.1f} | "
            f"{corner:.1f}{warning} | {extra * MM:.2f} | {stock.max_length * MM:g} / {spring.max_load:g} |"
        )
    lines += [
        "",
        "## Sheet parts (SendCutSend)",
        "",
        "| Part | Qty | Stock | Mass each | Notes |",
        "|---|---|---|---|---|",
    ]
    for name, (qty, part) in sorted(parts.sheets(arm).items()):
        if part.part_of:
            continue
        lines.append(
            f"| {name} | {qty} | {part.stock} | {part.mass * 1000:.0f} g | {part.note} |"
        )
    for part in hubs.tooling(arm):
        lines.append(
            f"| {part.name} | {part.qty} | {part.stock} | {part.mass * 1000:.0f} g | {part.note} |"
        )
    holes: Counter = Counter()
    for qty, part in parts.sheets(arm).values():
        for hole in part.holes:
            holes[(hole.kind, hole.note)] += qty
    lines += [
        "",
        "Holes: "
        + "; ".join(
            f"{n}× {kind} ({note})" for (kind, note), n in sorted(holes.items())
        ),
        "",
    ]
    lines += ["## Tube cuts and clamp fit", ""]
    for name, link in arm.links.items():
        if link.tube:
            length = parts.solids(arm, link)[0].size[2]
            lines.append(f"- {name} tube, {length * MM:g} mm finished length")
    layout, stock = hubs.layout(arm), catalog.load()
    shoulder = layout.shoulder
    reach = shoulder.engagement(layout.outer)
    lines.extend(
        [
            "",
            (
                f"**HOLD shoulder preload.** Tap the rear strap M3 through. M3 × {shoulder.bolt * MM:g} gives "
                f"{reach * MM:g} mm nominal penetration and {(layout.t - reach) * MM:g} mm tip recess. "
                "Check usable engagement, aluminium thread stripping, retention and tube crush before tightening."
            ),
            "",
            *(fasteners.cut_list(arm) if arm.linkage_reference else []),
            "",
            "## Clamp sleeves",
        ]
    )
    support = layout.end_clamp.support
    bodies, _ = parts.assembly(arm, closed=True, mounted=True)
    sleeves = Counter(
        (s.name.endswith("_cross"), s.size[2])
        for solids in bodies.values()
        for s in solids
        if s.name.endswith(("_support", "_cross"))
    )
    od, bore = arm.drive.rod
    lines += [
        "",
        f"Cut sleeves from {arm.drive.rod_grade} tube stock, Ø{od * MM:g} OD × Ø{bore * MM:g} ID in mm.",
        "",
        "| Sleeve | Qty | Rough cut (mm) | Finished (mm) |",
        "|---|---:|---:|---:|",
    ]
    for label, length, drilled in (
        ("Tube clamps", support.length, False),
        ("Elbow core", arm.arm.core_sleeve, False),
        (
            f"Fork ties, drill Ø{stock.spacers['m6'].bore * MM:g} mm",
            arm.arm.core_sleeve,
            True,
        ),
    ):
        if not arm.linkage_reference and drilled:
            continue
        lines.append(
            f"| {label} | {sleeves[drilled, length]} | {(length + arm.arm.cut_allowance) * MM:g} | {length * MM:g} |"
        )
    lines += [
        "",
        (
            f"Print `prints/cut_jig.stl` once. Fit two fully threaded M3 × {cut_jig.SCREW:g} mm screws and four regular M3 nuts. "
            "Calibrate each stop on scrap, score the tube, remove the gauge and finish the cut. "
            "Deburr and square the ends to final length. See `hardware/cut-jig.md`."
        ),
        "",
        (
            f"Centred tube sleeves have a {support.available * MM:.3f} mm chord "
            f"({(support.available - support.length) * MM:.3f} mm gap). "
            "The screw alone cannot centre the sleeve. Check retention and fit on an offcut."
        ),
        (
            "**HOLD forearm roll and fork.** See hardware/roll.md before ordering. "
            "Check tab fit, tube grip, bearing alignment, axial retention, "
            "servo mount, belt, spring and sensor interfaces."
            + (
                " See roll.md for the load checks. Fit samples only."
                if arm.inner_drive
                else " Transmission envelopes only."
            )
        ),
        "",
        (
            "**HOLD M6 fork ties.** Bolt lengths below are finished envelopes. Verify McMaster grip, "
            "thread runout, nut engagement and tip clearance. Match both drilled sleeves to the four "
            "core sleeves. Check sleeve seating, ear strength and bolt bending before loading."
        ),
        "",
        _elbow_notes(arm),
    ]
    lines += ["", "## Bought parts", "", "| Part | Qty | Where |", "|---|---|---|"]
    totals: Counter = Counter()
    where: dict[str, list[str]] = {}
    for item in parts.items(arm):
        totals[item.part] += item.qty
        where.setdefault(item.part, []).append(f"{item.qty} {item.where}")
    for part, qty in sorted(totals.items()):
        lines.append(f"| {part} | {qty} | {', '.join(where[part])} |")
    printed = sorted(
        s.name
        for solids_ in bodies.values()
        for s in parts.primitives(solids_)
        if s.printed
    )
    lines += (
        ["", "## Printed parts (PETG)", ""] + [f"- {name}" for name in printed] + [""]
    )
    if arm.inner_drive:
        lines.append(
            "Roll HOLD samples in prints/HOLD_roll_*.stl — 1 cradle, 1 annular 50T pulley, 1 cage, 1 lid and 3 identical collars. Fit coupons only."
        )
    if arm.bank.enabled:
        lines.append(
            "Forearm fit samples only (HOLD) include "
            + ", ".join(f"`prints/{p.name}.stl`" for p in arm.bank_model.prints)
            + ". Verify `sheet/HOLD_forearm_plate.dxf` before cutting.\n"
        )
    return "\n".join(lines)
