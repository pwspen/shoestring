"""Build the checkout's SERVO6 firmware without opening any device."""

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


def build(*, host_checks=False):
    """Return exactly the validated bytes from this invocation."""
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    # The compiler can reuse cached objects, but never a previous linked image.
    with tempfile.TemporaryDirectory(dir=OUTPUT.parent) as folder:
        tmp = Path(folder)
        shutil.copyfile(PROJECT / "platformio.ini", tmp / "platformio.ini")
        try:
            with ZipFile(PROJECT / "servo6-source.zip") as release:
                for item in release.infolist():
                    if item.filename.startswith("src/") or (
                        host_checks and item.filename.startswith("check/")
                    ):
                        release.extract(item, tmp)
        except BadZipFile as exc:
            raise ValueError("Damaged SERVO6 source package") from exc
        xdrive.require((tmp / "src/main.cpp").is_file(), "Missing SERVO6 source")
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
        print(f"Building SERVO6 from {PROJECT}", flush=True)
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
        if host_checks:
            for script in ("test.sh", "control.sh"):
                subprocess.run(["sh", f"check/{script}"], cwd=tmp, env=env, check=True)
        image = tmp / ".pio/build/servo/firmware.bin"
        blob = image.read_bytes()
        xdrive.validate(blob, servo=True)
        xdrive.require(
            b"TEST SERVO6 " in blob and b"TRACE4 READY" not in blob,
            "Expected SERVO6 from the checkout",
        )
        image.replace(OUTPUT)
    print(f"Built {OUTPUT} SHA256 {xdrive.digest(blob)}", flush=True)
    return blob


if __name__ == "__main__":
    try:
        build(host_checks=sys.argv[1:] == ["--check"])
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        sys.exit(f"Firmware build failed. {exc}")
