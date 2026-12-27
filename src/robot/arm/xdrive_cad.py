"""Native Mini stack. Datum is the plate underside at the rotor axis, in mm."""

import json
from collections import defaultdict
from itertools import product
from pathlib import Path

from . import catalog

BOARD = "#17212a"
PLATE = "#383d47"
BLACK = "#24232a"
STEEL = "#aeb8c6"
BRASS = "#dbad56"
IVORY = "#eee6d2"
GREEN = "#63a635"
SIGNS = (-1, 1)


class Stack:
    def __init__(self, part):
        self.commands = []
        self.colors = defaultdict(list)
        self.groups = defaultdict(list)
        self.group = ""
        self.dim = part.estimates
        for name in ("width", "depth", "height", "plate", "spacer", "encoder"):
            self.parameter(name, getattr(part, name) * 1000)
        for name, value in self.dim.items():
            self.parameter(name, value * 1000)
        self.parameter("boardZ", "plate + spacer")
        self.parameter("topZ", "boardZ + pcb")
        self.parameter("chipFace", "boardZ - encoder")
        self.parameter("terminalTop", "height - studDrop")
        self.step(
            "document.metadata.set",
            values={
                "description": f"MKS XDrive Mini · {part.mass * 1000:g} g measured with fasteners",
                "org.robot.xdrive": {
                    "assembly_mass_g": part.mass * 1000,
                    "datum": "Z0 plate underside, XY origin on encoder axis",
                    "estimates": ", ".join(self.dim),
                },
                "revision": "55 x 50 mm sample. Confirm hole pattern before drilling.",
            },
        )

    def parameter(self, name, value):
        expression = value if isinstance(value, str) else f"{value:g} mm"
        self.step("parameters.add", name=name, expression=expression)

    def step(self, command, **params):
        self.commands.append({"command": command, "params": params})

    def feature(self, name, color):
        if color:
            self.colors[color].append(name)
            self.groups[self.group].append(name)
            return {"operation": "new", "body_name": name}
        return {"operation": "cut", "targets": [name]}

    def box(self, name, color, center, x, y, z):
        self.step(
            "solid.box",
            center=center,
            length=x,
            width=y,
            height=z,
            **self.feature(name, color),
        )

    def cylinder(self, name, color, base, d, h, axis="Z"):
        self.step(
            "solid.cylinder",
            base=base,
            diameter=d,
            height=h,
            axis=axis,
            **self.feature(name, color),
        )

    def profile(self, label, z, shape, params, body, color, depth):
        self.step("sketch.create", name=label, plane="XY", offset=z)
        self.step("sketch." + shape, **params)
        self.step("sketch.finish")
        self.step(
            "solid.extrude", sketch=label, distance=depth, **self.feature(body, color)
        )

    def finish(self):
        for color, names in self.colors.items():
            self.step("appearance.assign", bodies=names, color=color)
        for name, names in self.groups.items():
            self.step("component.create", name=name, activate=False)
            self.step("component.move_bodies", component=name, bodies=names)
        self.step("browser.visibility", folder="sketches", visible=False)
        self.step("view.fit")
        return {"commands": self.commands}


def stations():
    for side, row in product(SIGNS, (-1, 0, 1)):
        yield f"{side} {row}", f"{side} * pitchX / 2", f"{row} * pitchY / 2"


def plates(s, part):
    for name, color, z, t, mid in (
        ("Heat spreader", PLATE, "0 mm", "plate", part.plate / 2),
        (
            "Mini PCB",
            BOARD,
            "boardZ",
            "pcb",
            part.plate + part.spacer + part.estimates["pcb"] / 2,
        ),
    ):
        s.group = name + " assembly"
        s.box(name, color, [0, 0, f"{z} + {t}/2"], "width", "depth", t)
        s.step(
            "solid.fillet",
            body=name,
            radius="corner",
            edges=[
                [i * part.width * 500, j * part.depth * 500, mid * 1000]
                for i, j in product(SIGNS, repeat=2)
            ],
        )
        for _, x, y in stations():
            s.cylinder(name, None, [x, y, z], "bore", t)
        if color == PLATE:
            s.cylinder(name, None, [0, 0, 0], "window", "plate")
            for i, j in product(SIGNS, repeat=2):
                s.profile(
                    f"Vent {i} {j}",
                    0,
                    "slot.center_to_center",
                    {
                        "p0": [f"{i} * slotStart", f"{j} * slotStart"],
                        "p1": [f"{i} * slotEnd", f"{j} * slotEnd"],
                        "width": "slotWidth",
                    },
                    name,
                    None,
                    "plate",
                )


def hardware(s):
    s.group = "Six fastener stacks"
    for key, x, y in stations():
        nut = "Nut " + key
        s.profile(
            "Hex " + key,
            "-nutHeight",
            "polygon.circumscribed",
            {"center": [x, y], "radius": "nutFlat/2", "sides": 6},
            nut,
            STEEL,
            "nutHeight",
        )
        s.cylinder(nut, None, [x, y, "-nutHeight"], "shaft", "nutHeight")
        bush = "Spacer " + key
        s.cylinder(bush, IVORY, [x, y, "plate"], "bush", "spacer")
        s.cylinder(bush, None, [x, y, "plate"], "bore", "spacer")
        s.cylinder(
            "Stud " + key, STEEL, [x, y, "-studDrop"], "shaft", "topZ + studDrop"
        )
        head = "Button " + key
        s.cylinder(head, BLACK, [x, y, "topZ"], "head", "headHeight")
        s.cylinder(head, None, [x, y, "topZ + headHeight/2"], "shaft", "headHeight/2")


def underside(s):
    s.group = "Rotor sensing"
    s.box(
        "AS5047", BLACK, [0, 0, "boardZ - encoder/2"], "sensorX", "sensorY", "encoder"
    )
    for sign, i in product(SIGNS, range(7)):
        s.box(
            f"U8 lead {sign} {i}",
            STEEL,
            [
                f"{sign} * (sensorX/2 + encoder/2)",
                f"{i - 3} * sensorY/8",
                "boardZ - encoder/4",
            ],
            "encoder",
            "sensorY/15",
            "encoder/2",
        )
    s.group = "Thermal interface"
    for side in SIGNS:
        for i in range(4):
            x = f"{side} * (powerX - {i} * powerPitch)"
            s.box(
                f"Power stage {side} {i}",
                BLACK,
                [x, "powerY", "boardZ - (spacer-padThickness)/2"],
                "powerWidth",
                "powerDepth",
                "spacer-padThickness",
            )
            s.box(
                f"Thermal pad {side} {i}",
                "#77a9d5",
                [x, "powerY", "plate + padThickness/2"],
                "powerWidth",
                "powerDepth",
                "padThickness",
            )


def terminals(s):
    s.group = "Power terminals"
    for i in range(7):
        x = f"{i - 3} * terminalPitch"
        y = "depth/2 - terminalDepth/2"
        name = f"Terminal {i + 1}"
        s.box(
            name,
            GREEN,
            [x, y, "(topZ+terminalTop)/2"],
            "terminalPitch",
            "terminalDepth",
            "terminalTop-topZ",
        )
        s.cylinder(
            name,
            None,
            [x, y, "terminalTop - terminalPitch"],
            "terminalPitch*0.79",
            "terminalPitch",
        )
        screw = f"Clamp {i + 1}"
        s.cylinder(
            screw,
            STEEL,
            [x, y, "terminalTop - terminalPitch"],
            "terminalPitch*0.69",
            "terminalPitch*0.8",
        )
        s.box(
            screw,
            None,
            [x, y, "terminalTop-terminalPitch/4"],
            "terminalPitch",
            "terminalPitch/8",
            "terminalPitch/10",
        )
        throat = [x, "depth/2-terminalDepth/4", "topZ + terminalPitch"]
        s.box(
            name,
            None,
            throat,
            "terminalPitch*0.74",
            "terminalDepth/2",
            "terminalPitch*0.76",
        )
        s.box(
            f"Cage {i + 1}",
            BRASS,
            [x, "depth/2-terminalDepth*0.45", throat[2]],
            "terminalPitch*0.7",
            "terminalDepth/10",
            "terminalPitch*0.7",
        )


def capacitors(s):
    s.group = "DC link"
    for i in range(5):
        x = f"{i - 2} * canPitch"
        s.cylinder(
            f"Sleeve {i + 1}", BLACK, [x, "canY", "topZ"], "canOD", "canHeight*0.92"
        )
        cap = f"Capacitor {i + 1}"
        s.cylinder(
            cap,
            STEEL,
            [x, "canY", "topZ + canHeight*0.92"],
            "canOD*0.93",
            "canHeight*0.08",
        )
        for a, b in (("canOD*0.6", "canOD/40"), ("canOD/40", "canOD*0.6")):
            s.box(cap, None, [x, "canY", "topZ + canHeight"], a, b, "canHeight/20")


def signals(s):
    s.group = "Signal connectors"
    for i in range(4):
        x = f"{i - 1.5} * headerPitch"
        z = "topZ+headerHeight/2"
        shell = f"Header {i + 1}"
        s.box(
            shell,
            IVORY,
            [x, "(headerDepth-depth)/2", z],
            "headerWidth",
            "headerDepth",
            "headerHeight",
        )
        s.box(
            shell,
            None,
            [x, "headerDepth/3-depth/2", z],
            "headerWidth*0.8",
            "headerDepth*2/3",
            "headerHeight*0.66",
        )
        for j in range(4):
            s.box(
                f"Contact {i + 1}.{j + 1}",
                BRASS,
                [f"{x} + {j - 1.5} * headerWidth/5", "headerDepth/2-depth/2", z],
                "headerWidth/18",
                "headerDepth/3",
                "headerHeight/10",
            )
    s.box(
        "USB",
        STEEL,
        ["(width-usbDepth)/2", "-depth/4", "topZ+usbHeight/2"],
        "usbDepth",
        "usbWidth",
        "usbHeight",
    )
    s.box(
        "USB",
        None,
        ["width/2", "-depth/4", "topZ+usbHeight/2"],
        "usbDepth*1.6",
        "usbWidth*0.9",
        "usbHeight*0.8",
    )
    s.box(
        "USB tongue",
        BLACK,
        ["width/2-usbDepth/2", "-depth/4", "topZ+usbHeight/2"],
        "usbDepth*0.6",
        "usbWidth*0.72",
        "usbHeight*0.18",
    )
    s.box(
        "Side port",
        IVORY,
        ["(headerDepth-width)/2", "-depth/4", "topZ+headerHeight/2"],
        "headerDepth",
        "headerWidth",
        "headerHeight",
    )
    s.box(
        "Side port",
        None,
        ["-width/2", "-depth/4", "topZ+headerHeight/2"],
        "headerDepth*1.5",
        "headerWidth*0.8",
        "headerHeight*0.7",
    )


def populate(s):
    """Visible package envelopes from the sample photos, without routing detail."""
    s.group = "Board details"
    for i in range(8):
        x = f"{i - 3} * terminalPitch" if i < 7 else "-3 * terminalPitch"
        y = (
            f"passiveY - {i % 2} * passiveLength"
            if i < 7
            else "passiveY - 2 * passiveLength"
        )
        s.box(
            f"Ceramic {i + 1}",
            "#d4a66a",
            [x, y, "topZ + passiveHeight/2"],
            "passiveWidth*0.75",
            "passiveLength",
            "passiveHeight",
        )
        for sign in SIGNS:
            s.box(
                f"End {i + 1} {sign}",
                STEEL,
                [f"{x} + {sign} * passiveWidth*0.4375", y, "topZ+passiveHeight/2"],
                "passiveWidth/8",
                "passiveLength",
                "passiveHeight",
            )
    for side in SIGNS:
        x = f"{side} * switchPitch/2"
        s.box(
            f"Switch {side}",
            STEEL,
            [x, "logicY", "topZ+chipHeight/2"],
            "switchSize",
            "switchSize",
            "chipHeight",
        )
        s.cylinder(
            f"Key {side}",
            IVORY,
            [x, "logicY", "topZ+chipHeight"],
            "switchSize*0.62",
            "chipHeight/2",
        )
    for index in (-1, 0, 1):
        x = f"{index} * switchPitch"
        s.box(
            f"IC {index}",
            BLACK,
            [x, "logicY", "topZ+chipHeight/2"],
            "chipWidth",
            "chipLength",
            "chipHeight",
        )
        for side, pin in product(SIGNS, range(4)):
            s.box(
                f"Pin {index} {side} {pin}",
                STEEL,
                [
                    f"{x} + {side} * chipWidth*0.625",
                    f"logicY + {pin - 1.5} * chipLength/4",
                    "topZ+chipHeight/5",
                ],
                "chipWidth/4",
                "chipLength/9",
                "chipHeight*0.4",
            )


def script():
    part = catalog.load().xdrive_mini
    s = Stack(part)
    plates(s, part)
    hardware(s)
    underside(s)
    terminals(s)
    capacitors(s)
    signals(s)
    populate(s)
    return s.finish()


if __name__ == "__main__":
    path = Path("build/xdrive-mini.json")
    path.parent.mkdir(exist_ok=True)
    path.write_text(json.dumps(script(), indent=2) + "\n")
    print(path)
