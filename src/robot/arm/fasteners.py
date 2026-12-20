"""Shopping targets for one six-line arm, separate from the claw purchase BOM."""

from collections import Counter, defaultdict

from robot.arm import catalog, fingers, hubs, parts, tripod
from robot.arm.bank.fixed import PIN_LENGTH, SLOT
from robot.arm.solid import Fastener
from robot.arm.spec import Arm

MM = 1000


def cut_list(arm: Arm) -> list[str]:
    if not arm.linkage_reference:
        from robot.arm.capstan import report

        return list(report(arm))
    tube = parts.spacer_stock(arm)
    lines = [
        "## Rod-end spacer cuts",
        "",
        f"One {tube.part} (mm) for {tube.where}. Verify the bore, square both faces and match each pair.",
        "",
        "| Finished mm | Rough mm | Qty | Locations |",
        "|---:|---:|---:|---|",
    ]
    for width, places in parts.spacer_cuts(arm).items():
        uses = ", ".join(f"{n} {name}" for name, n in Counter(places).items())
        lines.append(
            f"| {width * MM:g} | {(width + arm.arm.cut_allowance) * MM:g} | {len(places)} | {uses} |"
        )
    return lines


def study_items(arm: Arm) -> list[Fastener]:
    """Count installed fit-study parts separately, including both screws per tower."""
    bank = arm.bank_model
    counts = Counter(p.name for _, p, _ in bank.instances())
    band = catalog.load().shims["bank_band"]
    items = [
        hubs.bolt_item(
            "m3",
            bank.layout.foot_screw / MM,
            counts["Foot_0"] + counts["Foot_1"],
            "tower feet",
        ),
        hubs.bolt_item("m2", bank.ring.bolt.lengths[0], counts["PCB_bolt"], "Hall PCB"),
        Fastener(
            f"Ø{SLOT} × {PIN_LENGTH} cross pin", counts["Cross_pin"], "plunger stops"
        ),
        Fastener(
            f"Ø{bank.axle:g} × {PIN_LENGTH} axle", counts["Axle"], "idler pulleys"
        ),
        hubs.bolt_item(
            "m3", bank.cradle.anchor_length / MM, counts["Anchor_bolt"], "servo anchors"
        ),
        hubs.bolt_item(
            "m3",
            bank.cradle.length / MM,
            counts["Clamp_bolt_0"] + counts["Clamp_bolt_1"],
            "servo clamps",
        ),
        Fastener(
            "M3 plain hex nut",
            counts["Anchor_nut"] + counts["Clamp_nut_0"] + counts["Clamp_nut_1"],
            "servo anchors and clamps",
        ),
        Fastener(
            f"Ø{band.bore * MM:g} ID × {band.thickness * MM:g} wide swage band",
            counts["Clamp_band"],
            "tube clamp",
        ),
    ]
    bodies, _ = tripod.assembly(arm)
    # Count each through screw once at its shank. The matching plain nuts
    # are distinct from the locknuts in the frame kits.
    for body in ("forearm", "hand"):
        for solid in bodies[body]:
            name = solid.name
            if name.startswith("wrist_axle"):
                diameter = arm.tripod.pulley_pin * MM
                items.append(
                    Fastener(
                        f"Ø{diameter:g} × {solid.size[0] * MM:g} steel pin",
                        1,
                        "wrist idlers",
                    )
                )
            elif name.startswith("mount") and name.endswith("_spacer"):
                outer, inner, length = solid.size
                items.append(
                    Fastener(
                        f"Ø{2 * inner * MM:g} × Ø{2 * outer * MM:g} × {length * MM:g} plain spacer",
                        1,
                        "tool mount",
                    )
                )
            elif name.endswith("_shank") and (
                body == "hand" or name.startswith("wrist_")
            ):
                radius, length, _ = solid.size
                key = f"m{2 * radius * MM:g}"
                if name.startswith(("register", "mount")):
                    where = "tool mount"
                elif name.startswith("block"):
                    where = "finger blocks"
                elif name.startswith("ferrule"):
                    where = "Bowden stops"
                elif name.startswith("wrist_hub"):
                    where = "D-shaft hubs"
                elif name.startswith("wrist_station"):
                    where = "wrist supports"
                elif name.startswith("wrist_pinch"):
                    where = "wrist collar"
                else:
                    where = "rib clamps"
                items.append(hubs.bolt_item(key, length, 1, where))
                if not name.startswith(("wrist_hub", "block")):
                    items.append(Fastener(f"{key.upper()} plain hex nut", 1, where))
    pins = {k + end for k in fingers.DIGITS for end in ("_pin", "_bend_pin")}
    for body in ("hand", *fingers.BODIES):
        for solid in bodies[body]:
            if solid.name.startswith("yaw_pin") or solid.name in pins:
                radius, length, _ = solid.size
                items.append(
                    Fastener(
                        f"Ø{2 * radius * MM:g} × {length * MM:g} steel finger pin",
                        1,
                        body,
                    )
                )
    return items


def kit_index(stock: catalog.Catalog) -> dict[str, str]:
    """Match exact catalog items. The first matching kit wins on overlaps."""
    index = {}
    for name, kit in stock.kits.items():
        for key, lengths in kit.sockets.items():
            for length in lengths:
                index.setdefault(hubs.bolt_item(key, length, 1, "").part, name)
        for key in kit.nylocs:
            index.setdefault(f"nut {key} nyloc", name)
        for key in kit.washers:
            index.setdefault(f"{key.upper()} washer", name)
        for key in kit.shims:
            index.setdefault(f"shim {key}", name)
    return index


def label(part: str, stock: catalog.Catalog) -> str:
    """Display the BOM's SI hardware codes in shop units."""
    if part.startswith(("bolt ", "shoulder ", "standoff ")):
        family, key, _, value = part.split()
        length = float(value) * MM
        if family == "shoulder":
            bolt = stock.shoulder_bolts[key]
            return f"Ø{bolt.shoulder * MM:g} × {length:g} shoulder, {bolt.thread.upper()} thread"
        if family == "standoff":
            return f"{key.upper()} × {length:g} female–female hex standoff"
        style = "countersunk" if stock.bolts[key].sunk else "socket head"
        return f"{key.split('_')[0].upper()} × {length:g} {style}"
    if part.startswith("nut "):
        return part.split()[1].upper() + " nyloc"
    if part.startswith("shim "):
        shim = stock.shims[part.split()[1]]
        return (
            f"Ø{shim.bore * MM:g} × Ø{shim.outer * MM:g} × {shim.thickness * MM:g} shim"
        )
    if part.endswith(" washer"):
        od, height = stock.bolts[part.split()[0].lower()].washer
        return f"{part} Ø{od * MM:g} × {height * MM:g}"
    return part


def report(arm: Arm) -> str:
    stock = catalog.load()
    kits = kit_index(stock)
    shared = [
        i
        for i in parts.items(arm)
        if isinstance(i, Fastener) and not i.where.startswith("forearm yoke")
    ]
    study = study_items(arm)
    lines = [
        "# Fastener shopping list · one three-finger arm",
        "",
        (
            "Dimensions in mm. Quantities exclude spares. "
            "The kit names and sizes in catalog.toml are assumptions. Check quantities, grades, threads and head dimensions before ordering."
        ),
        "",
        (
            "Shared counts cover the frame and arm through the roll drive. The study column adds the six-servo bank and three-finger wrist on HOLD. "
            "The old yoke and claw hardware belong only to bom.md. Do not add the two lists."
        ),
        "",
    ]
    groups: dict[str, dict[str, list[Fastener]]] = defaultdict(
        lambda: defaultdict(list)
    )
    extra = "Separate purchases and cut stock"
    pending = "Unresolved connections"
    for item in shared + study:
        group = pending if item.pending else kits.get(item.part, extra)
        groups[group][item.part].append(item)
    held = Counter()
    for item in study:
        held[item.part] += item.qty
    kit_pieces = sum(i.qty for i in shared + study if i.part in kits and not i.pending)
    lines.extend(
        [
            (
                f"**{kit_pieces} pieces match the assumed kits**, including the study. "
                f"Check {len(groups[extra])} other hardware and stock lines separately."
            ),
            "",
        ]
    )
    for group in (*stock.kits, extra, pending):
        if not groups.get(group):
            continue
        lines.extend(
            [
                f"## {group}",
                "",
                "| Hardware | Shared | Study only | Total | Use |",
                "|---|---:|---:|---:|---|",
            ]
        )
        for key, items in sorted(groups[group].items()):
            total = sum(i.qty for i in items)
            locations = Counter()
            for item in items:
                locations[item.where.replace("_", " ")] += item.qty
            uses = (
                ", ".join(f"{n} {name}" for name, n in locations.items())
                if len(locations) > 1
                else next(iter(locations))
            )
            lines.append(
                f"| {label(key, stock)} | {total - held[key]} | {held[key]} | {total} | {uses} |"
            )
        lines.append("")
    lines.extend(
        [
            "Socket heads throughout, sized on the modelled stacks. Check the swept clearance under the deck and behind the moving cheeks before trading any for low heads. Verify the final locknut height on each stack.",
            "",
            "HOLD elbow parts until the groove, shim contact, play, shaft retention and removal checks in hardware/elbow.md pass.",
            "",
            "Still open beyond those counts",
            "",
            "- Pan, lift and elbow have virtual limits only. Hold powered testing until overtravel protection is designed and verified.",
            "- Ground and pan motor mounting, slide attachment and locking, cable ends and slide travel limits.",
            (
                "- Roll HOLD. Check coupling, bearing bonds, spring life and reader. Print one cradle, pulley, lid and cage plus three collars. See roll.md."
                if arm.inner_drive
                else "- Roll bearing capture, jackshaft carrier, pulley and spring attachment."
            ),
            "- The stock universal joint, shafts and hubs are trial envelopes. Omit them from orders pending the checks in hardware/wide-wrist.md.",
            "- Drum attachment, servo fit and nut retention, idler and pin retention, wrist and finger shaft retention, sensor mounts and tendon ends.",
            "",
            (
                "HOLD shoulder preload until thread strength and tube crush are verified. "
                "Verify bearing capture and capstan fastener engagement."
            ),
            "",
            *cut_list(arm),
            "",
        ]
    )
    return "\n".join(lines)
