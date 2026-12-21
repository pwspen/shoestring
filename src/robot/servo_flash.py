"""Build and install SERVO7 on the paired, stationary XDrive."""

import argparse
import fcntl
import os
import re
import select
import subprocess
import tempfile
import time
from dataclasses import replace
from pathlib import Path

from robot import servo_build, xdrive
from robot.servo_report import Sample
from robot.xdrive import require

RETAINED = {"TRACK_Q", "TRACK_D", "TRACK_DQ", "DECAY", "I2T", "Q_RESPONSE", "Q_EXCESS"}


def reports(fd, log):
    """Keep the same exclusive CDC handle through each check and command."""
    pending = b""
    off = recorder = False
    started = False
    halt = None
    deadline = time.monotonic() + 6
    while time.monotonic() < deadline:
        if not select.select([fd], [], [], 0.2)[0]:
            continue
        data = os.read(fd, 4096)
        require(data, "USB disconnected")
        log.write(data)
        lines = (pending + data).split(b"\n")
        pending = lines.pop()
        require(len(pending) <= 512, "Oversized USB report")
        for line in lines:
            line = line.rstrip(b"\r")
            if line.startswith(b"ADC_HALT reason="):
                halt = line.split(b"=", 1)[1].decode("ascii")
            elif line.startswith(xdrive.MARKER):
                require(line == xdrive.MARKER + b"servo", "Wrong application")
                off = True
            elif line == b"TRACE4 READY":
                recorder = True
            elif line.startswith(b"SERVO"):
                sample = Sample.parse(line)
                require(
                    sample.version in (4, 5, 6, 7), "Expected SERVO4 through SERVO7"
                )
                # Opening CDC can split the first report across the flush.
                if not off and sample.state in ("idle", "fault"):
                    require(not started and halt is None, "Missing gate-off marker")
                    continue
                if halt:
                    require(sample.fault == halt, "Mismatched halt")
                started = True
                yield replace(sample, gate_off=off, recorder=recorder)
                off = recorder = False
                halt = None
    raise ValueError("Timed out waiting for servo feedback")


def idle(stream, *, installed=False, version=4):
    first = previous = None
    for count, sample in enumerate(stream, 1):
        require(sample.gate_off, "Expected gates off")
        first = first or sample
        require(
            sample.version == first.version
            and sample.state == first.state
            and sample.run == first.run,
            "State changed",
        )
        if not installed and sample.state == "fault":
            require(
                sample.fault in RETAINED and sample.fault == first.fault,
                "Unexpected fault",
            )
            if count >= 12:
                print("Retained fault, readings frozen", sample, flush=True)
                print(
                    "q error mA",
                    sample.target - sample.q,
                    "|d| + |q| mA",
                    abs(sample.d) + abs(sample.q),
                )
                return sample
            continue
        require(sample.state == "idle", f"Expected idle, got {sample}")
        if installed:
            require(
                sample.version == version
                and sample.recorder == (version == 4)
                and not sample.checked
                and not sample.run,
                "Expected a fresh boot of the selected firmware",
            )
        if previous:
            require(
                0 < (sample.tick - previous.tick) % 2**32 <= 2000, "Stale telemetry"
            )
        previous = sample
        volts = sample.bus * 3.3 * 19 / 4095
        require(23 <= volts <= 25, "Unexpected supply")
        require(
            abs((sample.rotor - first.rotor + 8192) % 16384 - 8192) <= 16, "Rotor moved"
        )
        if count >= 80 and sample.ready:
            print(
                "Gates off, stationary",
                round(sample.rotor * 360 / 16384, 3),
                "degrees, bus V",
                round(volts, 3),
                flush=True,
            )
            return sample
    raise ValueError("Missing gate-off preflight")


def check(stream, stamp, version=4):
    tests = confirmations = peak = 0
    previous = stamp
    for s in stream:
        require(
            (s.tick - previous) % 2**32 == 400, "Missing or repeated check telemetry"
        )
        previous = s.tick
        require(s.version == version, "Firmware changed during check")
        require(s.state in ("idle", "test"), f"Check stopped. {s}")
        if s.state == "test":
            require(not confirmations and s.run == stamp, "Wrong rehearsal ID")
            tests += 1
        else:
            require(
                s.gate_off and s.recorder == (version == 4),
                "Unexpected gate-off report",
            )
            if not tests and not s.checked:
                continue
            require(
                s.run == stamp and s.checked and tests == 25, "Incomplete rehearsal"
            )
            confirmations += 1
        peak = max(peak, s.work)
        if confirmations >= 10 and s.ready:
            print(
                "Gate-off check passed, reports",
                tests,
                "peak us",
                round(peak / 168, 3),
                "margin us",
                round(50 - peak / 168, 3),
                "idle confirmations",
                confirmations,
            )
            return
    raise ValueError("No confirmed return to gate-off idle")


def send_once(fd, command):
    require(os.write(fd, command) == len(command), "Incomplete USB command")


def enter_dfu(board, folder):
    with (
        xdrive.serial_port(board) as fd,
        (folder / "retained.log").open("xb") as log,
    ):
        idle(reports(fd, log))
        log.flush()
        os.fsync(log.fileno())
        send_once(fd, b"!\nENTER DFU\n")
        time.sleep(0.3)


def verify(board, folder, version):
    with xdrive.serial_port(board) as fd, (folder / "check.log").open("xb") as log:
        stream = reports(fd, log)
        ready = idle(stream, installed=True, version=version)
        print("One disabled rehearsal. No drive or retry.", flush=True)
        send_once(fd, f"!\nTEST SERVO{version} {ready.tick}\n".encode())
        check(stream, ready.tick, version)


def install(image=None, *, last=False):
    require(not last or image is None, "Choose an image or --last")
    root = xdrive.BACKUPS
    latest = root / "last-servo"
    with (root / "update.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        prior = (root / "last-verified").read_text().strip()
        require(re.fullmatch("[0-9a-f]{64}", prior), "Invalid prior flash digest")
        if last:
            require(
                latest.is_file(),
                "No previously verified servo image",
            )
            image = Path(latest.read_text().strip())
        blob = servo_build.build() if image is None else image.read_bytes()
        xdrive.validate(blob, servo=True)
        version = next(
            (n for n in (7, 6, 5, 4) if f"TEST SERVO{n} ".encode() in blob), None
        )
        require(
            version is not None and (b"TRACE4 READY" in blob) == (version == 4),
            "Expected SERVO4 recorder, SERVO5, SERVO6 or SERVO7",
        )
        if last:
            require(
                image.parent.parent == root and image.name == "image.bin",
                "Invalid saved image path",
            )
            require(
                f"{xdrive.digest(blob)}  image.bin"
                in (image.parent / "SHA256SUMS").read_text().splitlines(),
                "Backup image mismatch",
            )
        board = xdrive.paired()
        tool = xdrive.tool_path()
        folder = Path(
            tempfile.mkdtemp(prefix=time.strftime("%Y%m%d-%H%M%S-"), dir=root)
        )
        print(
            "Paired",
            board.wait(xdrive.CDC),
            "image SHA256",
            xdrive.digest(blob),
            "log directory",
            folder,
            flush=True,
        )
        enter_dfu(board, folder)
        xdrive.flash(xdrive.Loader(board, tool), folder, prior, blob)
        verify(board, folder, version)
        xdrive.save(folder / "latest", str(folder / "image.bin").encode())
        (folder / "latest").replace(latest)
        print(
            f"\nFLASH SUCCESSFUL — SERVO{version} installed and verified. "
            "Controller idle, gates off.",
            flush=True,
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument(
        "--last",
        action="store_true",
        help="reinstall the last verified servo image without building",
    )
    source.add_argument(
        "image",
        nargs="?",
        type=Path,
        help="trusted servo.bin to install instead of building from the checkout",
    )
    args = parser.parse_args()
    os.umask(0o077)
    try:
        install(args.image, last=args.last)
    except BlockingIOError:
        parser.exit(
            1, "XDrive busy. Close motor and angle tabs and other serial clients.\n"
        )
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        parser.exit(1, f"Flash stopped. No retry. {exc}\n")


if __name__ == "__main__":
    main()
