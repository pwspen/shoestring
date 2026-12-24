"""USB update for the paired, secured, unloaded XDrive. Keep the cutoff in reach."""

import argparse
import os
import re
import select
import subprocess
import tempfile
import time
from pathlib import Path

from robot import firmware_limits, rust_build, xdrive
from robot.firmware_limits import ROTOR_COUNTS
from robot.rust_report import Sample
from robot.xdrive import require

REPORT_BYTES = 512  # unit: longest USB reply, board/main.rs
INSTALL_MOVEMENT_COUNTS = 16  # fixed: USB installer rotor tolerance
TARGET_DIR = Path.home() / ".cache/robot/xdrive-flash-target"


def build(target_dir=TARGET_DIR):
    # Build in a target directory that only this installer uses, so no other
    # build or checkout can leave an executable here, while cargo reuses the
    # dependencies it compiled for the previous flash.
    target_dir.mkdir(mode=0o700, parents=True, exist_ok=True)
    require(
        target_dir.is_dir() and not target_dir.is_symlink(),
        "Flash build directory is not a directory",
    )
    target_dir.chmod(0o700)
    output = target_dir / rust_build.TARGET / "release/bench.bin"
    output.unlink(missing_ok=True)
    subprocess.run(
        ["mise", "run", "firmware-rust"],
        cwd=Path(__file__).resolve().parents[2],
        env={**os.environ, "CARGO_TARGET_DIR": str(target_dir)},
        check=True,
    )
    return output.read_bytes()


def send(fd, command):
    line = command + b"\n"
    require(os.write(fd, line) == len(line), "Incomplete USB command")


def reply(fd, log, command):
    """Read a single bounded reply on the same locked port as the request."""
    send(fd, command)
    deadline = time.monotonic() + 2
    response = bytearray()
    while time.monotonic() < deadline:
        if not select.select([fd], [], [], 0.1)[0]:
            continue
        block = os.read(fd, 512)
        require(block, "USB disconnected")
        log.write(block)
        response.extend(block)
        require(len(response) <= REPORT_BYTES, "Oversized Rust response")
        if b"\n" in response:
            line, tail = response.split(b"\n", 1)
            require(not tail, "Unexpected additional response")
            return bytes(line)
    raise ValueError("Missing Rust USB response")


def profile(fd, log):
    line = reply(fd, log, b"PROFILE")
    require(
        re.fullmatch(rb"RUST off=1 ticks=[0-9]+(?: [a-z0-9_]+=-?[0-9]+)+", line),
        "Expected Rust gate-off profile",
    )
    print(line.decode("ascii"), flush=True)
    fields = line.split()[1:]
    values = dict(field.split(b"=", 1) for field in fields)
    require(len(values) == len(fields) and b"fault" in values, "Invalid Rust profile")
    return int(values[b"ticks"]), int(values[b"fault"]), line


def probe(fd, log):
    line = reply(fd, log, b"DFU?")
    token = line.removeprefix(rust_build.MARKER)
    require(
        token != line and re.fullmatch(rb"[0-9A-F]{8}", token),
        "Missing Rust gate-off update token",
    )
    return token


def stationary(fd, log, *, installed=False):
    """Confirm fresh, stationary feedback on the locked update port."""
    lim = firmware_limits.load()
    first = previous = None
    for count in range(1, 121):
        sample = Sample.parse(reply(fd, log, b"READ"))
        require(
            sample.gate_off and sample.state == "idle" and sample.target == 0,
            "Expected idle Rust firmware with zero current demand.",
        )
        if installed:
            require(not sample.checked and not sample.run, "Expected a fresh boot")
        first = first or sample
        require(first.run == sample.run, "State changed")
        if previous:
            require(
                0
                < (sample.tick - previous.tick) % 2**32
                <= 2000,  # fixed: preflight reports at most 100 ms apart
                "Stale telemetry",
            )
        previous = sample
        volts = sample.bus * firmware_limits.BUS_V_PER_COUNT
        low, high = lim["bus"]["start_adc"]
        require(low <= sample.bus <= high, "Unexpected supply")
        half = ROTOR_COUNTS // 2
        moved = abs((sample.rotor - first.rotor + half) % ROTOR_COUNTS - half)
        require(moved <= INSTALL_MOVEMENT_COUNTS, "Rotor moved")
        if count >= 80 and sample.ready:  # fixed: preflight polls at least 1.6 s
            print(f"Gates off, stationary, bus {volts:.3f} V", flush=True)
            return
        time.sleep(0.02)
    raise ValueError("Missing gate-off preflight")


def enter_dfu(board, folder, *, isolated):
    with xdrive.serial_port(board) as fd, (folder / "retained.log").open("xb") as log:
        # Discard any partial line from a previous client.
        require(
            reply(fd, log, b"!") == b"ERR disabled", "Unexpected Rust USB application"
        )
        _, fault, _ = profile(fd, log)
        if not isolated:
            require(
                not fault,
                "Inspect the latched fault. Connected updates need healthy idle telemetry.",
            )
            stationary(fd, log)
        token = probe(fd, log)
        log.flush()
        os.fsync(log.fileno())
        send(fd, b"ENTER DFU " + token)
        time.sleep(0.3)


def verify(board, folder, *, manual, expected=None):
    with xdrive.serial_port(board) as fd, (folder / "check.log").open("xb") as log:
        tick, fault, _ = profile(fd, log)
        probe(fd, log)
        # Allow the full 100 ms encoder acquisition deadline after timer start.
        time.sleep(0.15)
        # Also cancels the pending reset token.
        second, status, line = profile(fd, log)
        mismatch = firmware_limits.check_profile(line)
        require(not mismatch, mismatch or "")
        if expected is not None:
            require(
                f"design={expected}".encode() in line.split(),
                "Installed controller design did not verify.",
            )
        if not manual:
            second_ticks = firmware_limits.load()["clock"]["ticks_per_s"]
            require(
                fault == status == 0 and 0 < (second - tick) % 2**32 < second_ticks,
                "Rust booted without healthy sampling. Inspect the USB profile.",
            )
            stationary(fd, log, installed=True)
    if manual:
        print(
            "Flash and gate-off USB verified. Sampling unchecked with J4 unplugged. "
            "Remove USB and board power before reconnecting J4 and restarting."
        )
        return
    print("Rust bench firmware verified, gates off.")


def install(*, isolated=False, prepared=None):
    with xdrive.update_lock():
        expected = None
        if prepared is None:
            blob = build()
        else:
            blob, expected = prepared
            require(not isolated, "Prepared updates require a running Rust board.")
        rust_build.validate(blob)
        board = xdrive.paired()
        usb = xdrive.USB / board.port
        manual = (usb / "idProduct").read_text().strip() == xdrive.DFU
        require(
            isolated or not manual,
            "Board already in DFU. Hardware boot or recovery requires disconnected, "
            "insulated phases and --isolated. Remove USB and 24 V before wiring.",
        )
        require(
            manual or (usb / "product").read_text().strip() == xdrive.PRODUCT,
            "First Rust install requires hardware DFU. See src/robot/xdrive.md for the J4 procedure.",
        )
        tool = xdrive.tool_path()
        folder = Path(
            tempfile.mkdtemp(prefix=time.strftime("%Y%m%d-%H%M%S-"), dir=xdrive.BACKUPS)
        )
        print("Image SHA256", xdrive.digest(blob), "log directory", folder, flush=True)
        if not manual:
            enter_dfu(board, folder, isolated=isolated)
        try:
            loader = xdrive.Loader(board, tool)
        except ValueError as exc:
            if manual:
                raise
            # Distinguish a failed handoff from a missing or different device.
            # Never retry the reset, reopen CDC or start a write here.
            try:
                board.node(xdrive.CDC)
            except (OSError, ValueError):
                raise exc from None
            raise ValueError(
                "The paired Rust application is still on USB after the DFU request. "
                "No flash written. For hardware DFU see src/robot/xdrive.md. Remove USB "
                "and 24 V before isolating the motor phases and unplugging J4."
            ) from exc
        xdrive.flash(loader, folder, blob)
        verify(board, folder, manual=manual, expected=expected)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--isolated",
        action="store_true",
        help="first install or recovery only. Confirm all three phases are disconnected and insulated",
    )
    args = parser.parse_args()
    os.umask(0o077)
    try:
        if not args.isolated:
            print(
                "Keep the bare motor secured and stationary, cutoff in reach.",
                flush=True,
            )
        install(isolated=args.isolated)
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        parser.exit(1, f"Flash stopped. No retry. {exc}\n")


if __name__ == "__main__":
    main()
