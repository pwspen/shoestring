"""Package the disabled Rust F405 release for the paired DFU loader. No USB."""

import os
import struct
import subprocess
import sys
import zlib
from pathlib import Path

from robot import xdrive
from robot.xdrive import require

PRODUCT = "XDrive disabled rehearsal"
MARKER = b"XDRIVE RUST1 GATE_OFF "
TARGET = "thumbv7em-none-eabihf"


def validate(blob):
    raw = xdrive.validated_payload(blob)
    require(
        all(
            tag in raw
            for tag in (PRODUCT.encode(), MARKER, b"ENTER DFU ", b"REHEARSE off=")
        )
        and all(tag not in raw for tag in (xdrive.MARKER, b"RUN SERVO", b"TEST SERVO")),
        "Expected the disabled, USB-updatable Rust rehearsal",
    )
    # Independent reset, ADC, TIM2 and OTG_FS vectors, in application flash.
    vectors = [
        struct.unpack_from("<I", raw, i * 4)[0] for i in (1, 16 + 18, 16 + 28, 16 + 67)
    ]
    require(
        len(set(vectors)) == 4
        and all(v & 1 and 0x08000188 <= v < 0x08000000 + len(raw) for v in vectors),
        "Invalid Rust interrupt vectors",
    )


def package(raw):
    data = raw + bytes.fromhex("ffff11df8304000155464410")
    blob = data + struct.pack("<I", zlib.crc32(data) ^ 0xFFFFFFFF)
    validate(blob)
    return blob


def publish(elf):
    root = Path(
        subprocess.check_output(["rustc", "--print", "sysroot"], text=True).strip()
    )
    host = subprocess.check_output(
        ["rustc", "--print", "host-tuple"], text=True
    ).strip()
    tool = root / "lib/rustlib" / host / "bin/rust-objcopy"
    env = os.environ.copy()
    env["LD_LIBRARY_PATH"] = os.pathsep.join(
        filter(None, [str(root / "lib"), env.get("LD_LIBRARY_PATH")])
    )
    raw = subprocess.check_output([tool, "-O", "binary", elf, "-"], env=env)
    blob = package(raw)
    output = elf.with_suffix(".bin")
    output.write_bytes(blob)
    print(f"Built {output} ({len(raw)} flash bytes) SHA256 {xdrive.digest(blob)}")


if __name__ == "__main__":
    publish(Path(sys.argv[1]))
