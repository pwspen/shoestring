"""Pair, inspect or back up an XDrive Mini on Linux. Use mise run flash for updates."""

import argparse
import fcntl
import hashlib
import os
import re
import shutil
import struct
import subprocess
import tempfile
import termios
import time
import tty
import zlib
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path

USB = Path("/sys/bus/usb/devices")
TTY = Path("/sys/class/tty")
CONFIG = Path.home() / ".config/robot/xdrive"
BACKUPS = Path.home() / "xdrive-backups"
RULE = "70-robot-xdrive.rules"
FLASH = 1024 * 1024
SECTOR_SIZE = 16384
MAP = "@InternalFlash/0x08000000/04*016Kg,01*064Kg,07*128Kg"
PRODUCT = "XDrive Rust bench"
CDC = "5740"
DFU = "df11"


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def validated_payload(blob):
    """Check the common F405 image bounds, DFU suffix and reset vectors."""
    raw, suffix = blob[:-16], blob[-16:]
    require(
        2 * SECTOR_SIZE < len(raw) <= 4 * SECTOR_SIZE,
        "Expected three or four flash sectors",
    )
    require(
        suffix[:12] == bytes.fromhex("ffff11df8304000155464410"), "Wrong DFU target"
    )
    require(
        zlib.crc32(blob[:-4]) ^ 0xFFFFFFFF == int.from_bytes(blob[-4:], "little"),
        "DFU CRC mismatch",
    )
    sp, pc = struct.unpack_from("<II", raw)
    require(
        0x20000000 < sp <= 0x20020000
        and sp % 4 == 0
        and pc & 1
        and 0x08000000 < pc < 0x08000000 + len(raw),
        "Invalid reset vectors",
    )
    return raw


def validate_port(port):
    require(re.fullmatch(r"[0-9]+-[0-9]+(?:\.[0-9]+)*", port), "Invalid USB port")


@dataclass(frozen=True)
class Board:
    port: str
    serial: str

    def __post_init__(self):
        validate_port(self.port)
        require(re.fullmatch(r"[0-9A-Fa-f]{12}", self.serial), "Invalid STM32 serial")

    def node(self, mode):
        usb = USB / self.port

        def get(key):
            return (usb / key).read_text().strip()

        require(
            get("idVendor") == "0483"
            and get("idProduct") == mode
            and get("serial") == self.serial,
            "Unexpected USB identity or mode",
        )
        if mode == DFU:
            layout = (USB / (self.port + ":1.0") / "interface").read_text()
            require("".join(layout.split()) == MAP, "Unexpected internal flash layout")
            return Path(
                f"/dev/bus/usb/{int(get('busnum')):03d}/{int(get('devnum')):03d}"
            )
        require(
            mode == CDC and get("product") == PRODUCT,
            "Unexpected USB application",
        )
        ports = [
            p.name for p in TTY.glob("ttyACM*") if usb.resolve() in p.resolve().parents
        ]
        require(len(ports) == 1, "Expected one XDrive CDC port")
        return Path("/dev") / ports[0]

    def wait(self, mode, seconds=18):
        end = time.monotonic() + seconds
        reason = "No matching USB device"
        while time.monotonic() < end:
            try:
                path = self.node(mode)
                if os.access(path, os.R_OK | os.W_OK):
                    return path
                reason = f"Access denied to {path}. Check the installed XDrive rules."
            except (OSError, ValueError) as exc:
                reason = str(exc)
            time.sleep(0.15)
        raise ValueError(f"Waiting for 0483:{mode} on {self.port} failed. {reason}")

    def rules(self, uid):
        access = f'OWNER:="{int(uid)}", MODE:="0600"'
        return (
            f'SUBSYSTEM=="tty", KERNEL=="ttyACM*", KERNELS=="{self.port}", ATTRS{{idVendor}}=="0483", ATTRS{{idProduct}}=="5740", ATTRS{{serial}}=="{self.serial}", ENV{{ID_MM_DEVICE_IGNORE}}="1", {access}\n'
            f'SUBSYSTEM=="usb", ENV{{DEVTYPE}}=="usb_device", KERNEL=="{self.port}", ATTR{{idVendor}}=="0483", ATTR{{idProduct}}=="df11", ATTR{{serial}}=="{self.serial}", {access}\n'
        )


def paired():
    port, serial = (CONFIG / "board").read_text().split()
    return Board(port, serial)


def pair(port):
    # First install can start in hardware DFU. Check the full memory map.
    validate_port(port)
    board = Board(port, (USB / port / "serial").read_text().strip())
    board.node((USB / port / "idProduct").read_text().strip())
    CONFIG.mkdir(mode=0o700, parents=True, exist_ok=True)
    if (CONFIG / "board").exists():
        require(paired() == board, "A different XDrive is already paired")
    else:
        with (CONFIG / "board").open("x") as f:
            print(board.port, board.serial, file=f)
    (CONFIG / RULE).write_text(board.rules(os.getuid()))
    print("Paired on", board.port, "and wrote", CONFIG / RULE)


@contextmanager
def serial_port(board):
    path = board.wait(CDC)
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        require(
            board.node(CDC) == path and os.path.samestat(os.fstat(fd), path.stat()),
            "Serial device changed",
        )
        old = termios.tcgetattr(fd)
        try:
            tty.setraw(fd, termios.TCSANOW)
            cfg = termios.tcgetattr(fd)
            cfg[4] = cfg[5] = termios.B115200
            termios.tcsetattr(fd, termios.TCSANOW, cfg)
            termios.tcflush(fd, termios.TCIFLUSH)
            yield fd
        finally:
            try:
                termios.tcsetattr(fd, termios.TCSANOW, old)
            except termios.error:
                pass  # USB disconnect during handoff
    finally:
        os.close(fd)


def tool_path():
    installed = shutil.which("dfu-util")
    if installed:
        return Path(installed)
    local = CONFIG / "dfu-util-static"
    require(
        local.is_file()
        and digest(local.read_bytes())
        == "4bb88a54938d6000b3aeb4c9edeefdcfed4e3746fdb2e26c07c6df231e2034b9",
        "Install dfu-util 0.11",
    )
    return local


class Loader:
    def __init__(self, board, tool):
        self.board = board
        self.tool = tool
        self.path = board.wait(DFU)
        listing = self.run("-l")
        require(
            any(
                "alt=0" in line and MAP in "".join(line.split())
                for line in listing.splitlines()
            ),
            "Missing internal flash alt 0",
        )

    def run(self, *args):
        b = self.board
        require(b.node(DFU) == self.path, "DFU device changed")
        proc = subprocess.run(
            [self.tool, "-d", "0483:df11", "-p", b.port, "-S", b.serial, *args],
            check=False,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=120,
        )
        log = proc.stdout.decode(errors="replace").replace(b.serial, "[board]")
        require(proc.returncode == 0, log[-1000:])
        return log

    def read(self, path, size, *, leave=False):
        self.run(
            "-a",
            "0",
            "-s",
            f"0x08000000:{size}" + (":leave" if leave else ""),
            "-U",
            str(path),
        )
        data = path.read_bytes()
        require(len(data) == size, "Incomplete flash read")
        return data

    def program(self, path):
        self.run("-a", "0", "-s", "0x08000000", "-D", str(path))


def save(path, data):
    with path.open("xb") as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())


@contextmanager
def update_lock():
    BACKUPS.mkdir(mode=0o700, parents=True, exist_ok=True)
    with (BACKUPS / "update.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield


def backup():
    """Read a paired board already in hardware DFU without starting the app."""
    with update_lock():
        board = paired()
        board.node(DFU)
        loader = Loader(board, tool_path())
        folder = Path(
            tempfile.mkdtemp(prefix=time.strftime("backup-%Y%m%d-%H%M%S-"), dir=BACKUPS)
        )
        partial = folder / "flash.partial"
        data = loader.read(partial, FLASH)
        checksum = digest(data)
        with partial.open("rb") as f:
            os.fsync(f.fileno())
        partial.rename(folder / "flash.bin")
        save(folder / "SHA256SUMS", f"{checksum}  flash.bin\n".encode())
        print("Full backup", folder, "SHA256", checksum, "Board remains in DFU.")


def flash(loader, folder, blob):
    raw = validated_payload(blob)
    span = ((len(raw) + SECTOR_SIZE - 1) // SECTOR_SIZE) * SECTOR_SIZE
    with tempfile.TemporaryDirectory(dir=folder) as tmp:
        work = Path(tmp)
        image = work / "image.bin"
        image.write_bytes(blob)
        require(image.read_bytes() == blob, "Staged image verification failed")
        loader.program(image)
        after = loader.read(work / "sectors.bin", span)
        require(
            after == raw.ljust(span, b"\xff"),
            "Flash verification failed. Remain in DFU.",
        )
        save(
            folder / "verified.log",
            f"Image SHA256 {digest(blob)}\nVerified {span} bytes SHA256 {digest(after)}\n".encode(),
        )
        print("Verified", span, "bytes", flush=True)
        loader.read(work / "start-vector.bin", 2048, leave=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("pair").add_argument("port", help="USB topology, e.g. 1-3")
    commands.add_parser("status")
    commands.add_parser(
        "backup",
        help="save all 1 MiB from an isolated board already in DFU and leave it in DFU",
    )
    args = parser.parse_args()
    os.umask(0o077)
    try:
        if args.command == "pair":
            pair(args.port)
        elif args.command == "backup":
            backup()
        elif args.command == "status":
            board = paired()
            print("Paired XDrive on", board.port, board.wait(CDC, 2))
    except (ValueError, OSError, subprocess.TimeoutExpired) as exc:
        parser.exit(1, f"XDrive check stopped. {exc}\n")


if __name__ == "__main__":
    main()
