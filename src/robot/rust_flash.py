"""Install or update the Rust bench firmware on the isolated, paired XDrive."""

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

from robot import rust_build, xdrive
from robot.xdrive import require


def build():
    # Use a private target directory. A previous executable or another build
    # in the same checkout can never become this invocation's flash input.
    with tempfile.TemporaryDirectory() as folder:
        subprocess.run(
            ["mise", "run", "firmware-rust"],
            cwd=Path(__file__).resolve().parents[2],
            env={**os.environ, "CARGO_TARGET_DIR": folder},
            check=True,
        )
        return (Path(folder) / rust_build.TARGET / "release/bench.bin").read_bytes()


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
        require(len(response) <= 512, "Oversized Rust response")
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
    return int(values[b"ticks"]), int(values[b"fault"])


def probe(fd, log):
    line = reply(fd, log, b"DFU?")
    token = line.removeprefix(rust_build.MARKER)
    require(
        token != line and re.fullmatch(rb"[0-9A-F]{8}", token),
        "Missing Rust gate-off update token",
    )
    return token


def enter_dfu(board, folder):
    with xdrive.serial_port(board) as fd, (folder / "retained.log").open("xb") as log:
        # Discard any partial line from a previous client.
        require(
            reply(fd, log, b"!") == b"ERR disabled", "Unexpected Rust USB application"
        )
        profile(fd, log)
        token = probe(fd, log)
        log.flush()
        os.fsync(log.fileno())
        send(fd, b"ENTER DFU " + token)
        time.sleep(0.3)


def verify(board, folder, *, manual):
    with xdrive.serial_port(board) as fd, (folder / "check.log").open("xb") as log:
        tick, fault = profile(fd, log)
        probe(fd, log)
        # Allow the full 100 ms encoder acquisition deadline after timer start.
        time.sleep(0.15)
        second, status = profile(fd, log)  # Also cancels the pending reset token.
    if manual:
        print(
            "Flash and gate-off USB verified. Sampling unchecked with J4 unplugged. "
            "Remove USB and board power before reconnecting J4 and restarting."
        )
        return
    require(
        fault == status == 0 and 0 < (second - tick) % 2**32 < 20000,
        "Rust booted without healthy sampling. Inspect the USB profile.",
    )
    print("Rust bench firmware verified, gates off.")


def install():
    root = xdrive.BACKUPS
    with (root / "update.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        prior = (root / "last-verified").read_text().strip()
        require(re.fullmatch("[0-9a-f]{64}", prior), "Invalid prior flash digest")
        blob = build()
        rust_build.validate(blob)
        board = replace(xdrive.paired(), product=rust_build.PRODUCT)
        usb = xdrive.USB / board.port
        manual = (usb / "idProduct").read_text().strip() == xdrive.DFU
        require(
            manual or (usb / "product").read_text().strip() == board.product,
            "First Rust install requires hardware DFU. See src/robot/xdrive.md for the J4 procedure.",
        )
        tool = xdrive.tool_path()
        folder = Path(
            tempfile.mkdtemp(prefix=time.strftime("%Y%m%d-%H%M%S-"), dir=root)
        )
        print("Image SHA256", xdrive.digest(blob), "log directory", folder, flush=True)
        if not manual:
            enter_dfu(board, folder)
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
                "No flash written. Use hardware DFU with J4 unplugged as described "
                "in src/robot/xdrive.md. Remove USB and 24 V before touching J4."
            ) from exc
        xdrive.flash(loader, folder, prior, blob)
        verify(board, folder, manual=manual)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--isolated",
        required=True,
        action="store_true",
        help="confirm all three motor phases are disconnected and individually insulated",
    )
    parser.parse_args()
    os.umask(0o077)
    try:
        install()
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        parser.exit(1, f"Flash stopped. No retry. {exc}\n")


if __name__ == "__main__":
    main()
