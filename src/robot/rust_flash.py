"""Install or update the disabled Rust rehearsal on the isolated, paired XDrive."""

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

from robot import rust_build, servo_build, servo_flash, xdrive
from robot.xdrive import require


def build():
    # Use a private target directory. A previous executable or another build
    # in the same checkout can never become this invocation's flash input.
    with tempfile.TemporaryDirectory() as folder:
        subprocess.run(
            ["mise", "run", "firmware-rust"],
            cwd=servo_build.ROOT,
            env={**os.environ, "CARGO_TARGET_DIR": folder},
            check=True,
        )
        return (Path(folder) / rust_build.TARGET / "release/rehearse.bin").read_bytes()


def reply(fd, log, command):
    """Read a single bounded reply on the same locked port as the request."""
    servo_flash.send_once(fd, command + b"\n")
    deadline = time.monotonic() + 2
    response = bytearray()
    while time.monotonic() < deadline:
        if not select.select([fd], [], [], 0.1)[0]:
            continue
        block = os.read(fd, 512)
        require(block, "USB disconnected")
        log.write(block)
        response.extend(block)
        require(len(response) <= 512, "Oversized rehearsal response")
        if b"\n" in response:
            line, tail = response.split(b"\n", 1)
            require(not tail, "Unexpected additional response")
            return bytes(line)
    raise ValueError("Missing Rust USB response")


def profile(fd, log):
    line = reply(fd, log, b"PROFILE")
    require(
        re.fullmatch(rb"REHEARSE off=1 ticks=[0-9]+(?: [a-z0-9_]+=-?[0-9]+)+", line),
        "Expected Rust gate-off profile",
    )
    print(line.decode("ascii"), flush=True)
    fields = line.split()[1:]
    values = dict(field.split(b"=", 1) for field in fields)
    require(len(values) == len(fields) and b"fault" in values, "Invalid Rust profile")
    return int(values[b"ticks"]), int(values[b"fault"])


def handshake(board, folder, *, reset):
    """Confirm software DFU on every boot. Only the pre-write path sends ENTER."""
    path = folder / ("retained.log" if reset else "check.log")
    with xdrive.serial_port(board) as fd, path.open("xb") as log:
        # Discard any partial line from a previous client.
        require(
            reply(fd, log, b"!") == b"ERR disabled", "Unexpected Rust USB application"
        )
        tick, fault = profile(fd, log)
        if not reset:
            time.sleep(0.05)
            second, status = profile(fd, log)
            require(
                fault == status == 0 and 0 < (second - tick) % 2**32 < 20000,
                "Rust booted without healthy sampling. Inspect the USB profile.",
            )
        line = reply(fd, log, b"DFU?")
        require(
            line.startswith(rust_build.MARKER)
            and re.fullmatch(rb"[0-9A-F]{8}", line[len(rust_build.MARKER) :]),
            "Missing Rust gate-off update token",
        )
        if reset:
            log.flush()
            os.fsync(log.fileno())
            servo_flash.send_once(
                fd, b"ENTER DFU " + line[len(rust_build.MARKER) :] + b"\n"
            )
            time.sleep(0.3)
        else:
            # Consume the probe without leaving a pending reset authorization.
            profile(fd, log)


def install(*, restore=False):
    root = xdrive.BACKUPS
    with (root / "update.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        prior = (root / "last-verified").read_text().strip()
        require(re.fullmatch("[0-9a-f]{64}", prior), "Invalid prior flash digest")
        if restore:
            blob = servo_build.build()
            xdrive.validate(blob, servo=True)
            require(b"TEST SERVO7 " in blob, "Expected SERVO7")
        else:
            blob = build()
            rust_build.validate(blob)
        servo = xdrive.paired()
        rust = replace(servo, product=rust_build.PRODUCT)
        tool = xdrive.tool_path()
        folder = Path(
            tempfile.mkdtemp(prefix=time.strftime("%Y%m%d-%H%M%S-"), dir=root)
        )
        print("Image SHA256", xdrive.digest(blob), "log directory", folder, flush=True)
        # Only this command opts into the Rust CDC product. The usual servo
        # updater and pairing flow continue to require the original product.
        if (
            restore
            or (xdrive.USB / servo.port / "product").read_text().strip() == rust.product
        ):
            handshake(rust, folder, reset=True)
        else:
            servo_flash.enter_dfu(servo, folder)
        xdrive.flash(xdrive.Loader(servo, tool), folder, prior, blob)
        if restore:
            servo_flash.verify(servo, folder, 7)
            xdrive.save(folder / "latest", str(folder / "image.bin").encode())
            (folder / "latest").replace(root / "last-servo")
            print("SERVO7 verified, gates off.")
        else:
            handshake(rust, folder, reset=False)
            print("Rust rehearsal verified, gates off, USB update handshake available.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--isolated",
        required=True,
        action="store_true",
        help="confirm all three motor phases are disconnected and individually insulated",
    )
    parser.add_argument(
        "--restore-servo7",
        action="store_true",
        help="return from Rust to the SERVO7 build from this checkout",
    )
    args = parser.parse_args()
    os.umask(0o077)
    try:
        install(restore=args.restore_servo7)
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        parser.exit(1, f"Flash stopped. No retry. {exc}\n")


if __name__ == "__main__":
    main()
