"""One unloaded annular sensor board on the six printed guides. Local mm."""

import math
from functools import cached_property

from robot.arm import catalog
from robot.arm.bank import base
from robot.arm.bank.bodies import Body, spin
from robot.arm.bank.cartridge import DARK
from robot.arm.bank.fit import BOARD
from robot.arm.bank.frame import BOARD_COLOR
from robot.arm.bank.pocket import screw
from robot.arm.sheet import Hole, Sheet
from robot.arm.spec import SpecError

LIFT = 0.5  # seat projection above FR4
PACKAGE = (3, 2, 1.4)  # trial multi-axis Hall package, die at nominal centre


class Ring:
    def __init__(self, m):
        s = m.study
        self.outer, self.inner = (d * 500 for d in s.board)
        self.x = m.x
        self.hall = s.hall_offset * 1000
        self.seat = s.seat_diameter * 500
        self.window = self.seat + s.seat_clearance * 1000
        self.base = m.seat - BOARD - LIFT
        self.die_z = self.base - PACKAGE[2] / 2
        self.mount = (self.x + 4.5, -10)
        self.bolt = catalog.load().bolts["m2"]
        self.layout = m.layout
        if self.seat < m.spring.outer * 500 or self.window <= self.seat:
            raise SpecError("spring must bear entirely on the printed seat")
        if (
            self.inner <= m.layout.bank.bore * 500
            or self.x - self.window - self.inner < 0.5
        ):
            raise SpecError("insufficient board land beside bore")
        if self.hall - PACKAGE[1] / 2 < self.window + 0.3:
            raise SpecError("Hall package crowds seat window")

    @cached_property
    def outline(self):
        holes = [Hole((0, 0), self.inner / 500, note="outlet")]
        for i in range(6):
            for xy, d, name in (
                ((self.x, 0), self.window / 500, "spring"),
                (self.mount, self.bolt.clearance, "M2"),
            ):
                x, y, _ = spin((*xy, 0), i * self.layout.step)
                holes.append(Hole((x / 1000, y / 1000), d, note=name))
        return Sheet(
            "Board",
            "",
            BOARD / 1000,
            self.layout.bank.pcb_density,
            disc=self.outer / 500,
            holes=tuple(holes),
        )

    @cached_property
    def board(self):
        return base.blank(self.outline, BOARD_COLOR, self.base)

    def support(self, a):
        a.pin((self.x, 0, self.base - 1), self.seat, 1 + BOARD + LIFT, "spring land")
        a.pin((*self.mount, self.base - 8), 2.75, 8, "PCB lug")
        a.box(
            (
                self.x - 2,
                self.hall - PACKAGE[1] / 2 - 0.45,
                self.base - PACKAGE[2] - 0.5,
            ),
            (4, 2, PACKAGE[2] + 1),
            "Hall relief",
            cut=True,
        )
        a.pin(
            (*self.mount, self.base - 6),
            self.bolt.tap_drill * 500,
            7,
            "M2 pilot",
            cut=True,
        )

    def station(self):
        yield screw(
            "PCB_bolt",
            (*self.mount, self.base + BOARD),
            self.bolt.lengths[0] * 1000,
            "m2",
            tapped=True,
        )
        yield self.chip("Hall")

    def chip(self, name):
        dx, dy, dz = PACKAGE
        return Body(name, DARK).box(
            (self.x - dx / 2, self.hall - dy / 2, self.base - dz), PACKAGE
        )

    def routing(self):
        """Check annular copper lanes and straight branches up to the package edge."""
        width, gap, edge = 0.18, 0.18, 0.30
        outer = self.outer - edge - width / 2
        inner = outer - width - gap
        # Each side of the two-layer trial board gets a pair of concentric lanes.
        # Head keepouts apply on both sides to allow backing lands.
        obstacles = []
        for hole in self.outline.holes:
            radius = (
                self.bolt.head[0] * 500 if hole.note == "M2" else hole.diameter * 500
            )
            obstacles.append((hole.at[0] * 1000, hole.at[1] * 1000, radius))
        neck = inner - width / 2 - max(math.hypot(x, y) + r for x, y, r in obstacles)
        # Straight radial runs in the space between spring openings. By symmetry
        # the nearest features repeat every 60 degrees. Include both track edges.
        distance = math.hypot(self.x, self.hall)
        c, s = self.x / distance, self.hall / distance
        for x, y, r in obstacles:
            along = x * c + y * s
            across = y * c - x * s
            dx = max(0, distance - along, along - outer)
            dy = max(0, abs(across) - width - gap / 2)
            if math.hypot(dx, dy) < r + edge:
                raise SpecError("Hall fanout crosses a window or screw keepout")
        if neck < edge:
            raise SpecError("not enough outer PCB land for two tracks per face")
        return inner, outer, neck

    def access(self, m):
        """Install the populated board first, then springs, plungers and radial pins."""
        from manifold3d import Manifold

        from robot.arm.bank.idler_check import clear

        self.routing()
        # The springs, keys, pulleys and lines are absent during installation.
        # Extrude the board and die envelopes from the seated pose up to free air.
        height = m.height + self.layout.idler
        board = self.board.solid.scale((1, 1, height / BOARD)).translate(
            (0, 0, self.base * (1 - height / BOARD))
        )
        dx, dy, dz = PACKAGE
        chip = Manifold.cube((dx, dy, height)).translate(
            (self.x - dx / 2, self.hall - dy / 2, self.base - dz)
        )
        driver = Manifold.cylinder(height, 2.5, quality=48).translate(
            (*self.mount, self.base + BOARD + self.bolt.head[1] * 1000)
        )
        # A concentric tool pushes the Ø4 stop pin outwards from inside the bore.
        travel = m.travel / 2
        pin = (
            Manifold.cylinder(self.x + 8, 2, quality=48)
            .rotate((0, 90, 0))
            .translate((0, 0, m.study.stop_height * 1000 - travel))
        )
        for i in range(6):
            l = self.layout.channel(i)
            for p in m.station(l, travel, 0):
                if p.name in {"Tendon", "Outlet", "Wrap", "Cross_pin"}:
                    continue
                shape = p.solid.rotate((0, 0, i * l.step))
                clear(pin, shape, "stop pin entry / " + p.name)
                if p.name in {
                    "Saddle",
                    "Connector",
                    "STS3215",
                    "Spindle",
                    "Winder",
                    "Strap_A",
                    "Strap_B",
                }:
                    clear(board, shape, "board entry / " + p.name)
                    clear(chip, shape, "Hall entry / " + p.name)
                    clear(driver, shape, "driver / " + p.name)
        # The complete key passes through the guide. The spring is dropped on
        # before the plunger. The wider fork always stays above the shelf.
        key = m.study.key * 1000
        key_path = Manifold.cube((key, key, height)).translate(
            (m.x - key / 2, -key / 2, m.tip(m.travel))
        )
        spring_path = Manifold.cylinder(
            height, m.spring.outer * 500, quality=96
        ).translate((self.x, 0, m.seat))
        for part in [self.board, *m.saddle(l)]:
            clear(key_path, part.solid, "key entry / " + part.name)
            clear(spring_path, part.solid, "spring entry / " + part.name)
        if len(self.board.solid.decompose()) != 1:
            raise SpecError("disconnected annular PCB")

    def report(self):
        inner, outer, margin = self.routing()
        yield "## Annular Hall PCB"
        yield ""
        yield f"Ø{2 * self.outer:g} outside, Ø{2 * self.inner:g} through bore, {BOARD:g} mm thick. Six Ø{2 * self.window:g} windows clear Ø{2 * self.seat:g} printed lands by {self.window - self.seat:.2f} mm radially. Lands stand {LIFT:g} mm proud of the board."
        yield f"Underside at Z {self.base:.2f} mm. Die centre Z {self.die_z:.2f} mm, {self.hall:g} mm from the magnet axis. See sensing.json at alignment."
        yield f"Two 0.18 mm tracks per face with 0.18 mm gap at radii {inner:.2f} and {outer:.2f} mm. Minimum inner clearance {margin:.2f} mm, outer edge clearance 0.30 mm. Mechanical routing space only. Check footprints, vias, bus addresses and connector."
