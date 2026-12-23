"""Fixed 4138N79 shaft and rotating 5972K91 seats. All dimensions in mm."""

from dataclasses import dataclass


@dataclass(frozen=True)
class Axle:
    diameter: float = 8
    length: float = 100
    bearing: float = 22
    width: float = 7
    seat_allowance: float = 0.1
    shaft_allowance: float = 0.1
    spacer: float = 2
    collar: float = 8
    collar_od: float = 16
    clamp_width: float = 24
    screws: tuple = (-31, -19)
    screw_height: float = 11

    @property
    def seat(self):
        return (self.bearing + self.seat_allowance) / 2

    @property
    def bore(self):
        return (self.diameter + self.shaft_allowance) / 2


AXLE = Axle()
