"""Encode the KB2040 flash image for the RP2040 ROM loader."""

import struct
import sys
from pathlib import Path

from robot.rust_build import flash_bytes


def uf2(raw):
    if not 264 <= len(raw) <= 8 * 1024**2:
        raise ValueError("Invalid KB2040 image length")
    stack, reset = struct.unpack_from("<II", raw, 256)
    if not (
        0x20000000 < stack <= 0x20042000
        and 0x10000100 <= reset < 0x10000000 + len(raw)
        and reset & 1
    ):
        raise ValueError("Missing RP2040 application vectors")
    count = (len(raw) + 255) // 256
    return b"".join(
        struct.pack(
            "<8I256s220xI",
            0x0A324655,
            0x9E5D5157,
            0x2000,
            0x10000000 + offset,
            256,
            offset // 256,
            count,
            0xE48BFF56,
            raw[offset : offset + 256],
            0x0AB16F30,
        )
        for offset in range(0, len(raw), 256)
    )


if __name__ == "__main__":
    elf = Path(sys.argv[1])
    output = elf.with_suffix(".uf2")
    output.write_bytes(uf2(flash_bytes(elf)))
    print(output.resolve())
