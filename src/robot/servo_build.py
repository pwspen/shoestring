"""Build the checkout's SERVO5 firmware without opening any device."""

import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path
from zipfile import BadZipFile, ZipFile

from robot import xdrive

ROOT = Path(__file__).resolve().parents[2]
PROJECT = ROOT / "firmware/xdrive"
OUTPUT = ROOT / "build/xdrive/servo.bin"


def build():
    """Return exactly the validated bytes from this invocation."""
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    # The compiler can reuse cached objects, but never a previous linked image.
    with tempfile.TemporaryDirectory(dir=OUTPUT.parent) as folder:
        tmp = Path(folder)
        shutil.copyfile(PROJECT / "platformio.ini", tmp / "platformio.ini")
        try:
            with ZipFile(PROJECT / "servo5-source.zip") as release:
                for item in release.infolist():
                    if item.filename.startswith("src/"):
                        release.extract(item, tmp)
        except BadZipFile as exc:
            raise ValueError("Damaged SERVO5 source package") from exc
        xdrive.require((tmp / "src/main.cpp").is_file(), "Missing SERVO5 source")
        env = {
            key: value
            for key, value in os.environ.items()
            if not key.startswith("PLATFORMIO_") or key == "PLATFORMIO_CORE_DIR"
        }
        # PlatformIO probes xdg-user-dir even on headless Linux.
        env["PATH"] = os.pathsep.join(
            p for p in os.get_exec_path() if os.access(p, os.X_OK)
        )
        env["PLATFORMIO_BUILD_CACHE_DIR"] = str(OUTPUT.parent / "cache")
        print(f"Building SERVO5 from {PROJECT}", flush=True)
        subprocess.run(
            [
                "uv",
                "tool",
                "run",
                "--python",
                sys.executable,
                "--from",
                "platformio==6.1.18",
                "pio",
                "run",
                "-e",
                "servo",
                "-j",
                "4",
                "--silent",
            ],
            cwd=tmp,
            env=env,
            check=True,
        )
        image = tmp / ".pio/build/servo/firmware.bin"
        blob = image.read_bytes()
        xdrive.validate(blob, servo=True)
        xdrive.require(
            b"TEST SERVO5 " in blob and b"TRACE4 READY" not in blob,
            "Expected SERVO5 from the checkout",
        )
        image.replace(OUTPUT)
    print(f"Built {OUTPUT} SHA256 {xdrive.digest(blob)}", flush=True)
    return blob


if __name__ == "__main__":
    try:
        build()
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        sys.exit(f"Firmware build failed. {exc}")
