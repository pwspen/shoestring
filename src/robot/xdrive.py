"""Update a paired XDrive Mini V1.0 on Linux. See xdrive.md for phase isolation."""

import argparse
import fcntl
import hashlib
import os
import re
import select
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
SECTORS = 3 * 16384
MAP = "@InternalFlash/0x08000000/04*016Kg,01*064Kg,07*128Kg"
MARKER = b"XDRIVE DFU1 GATE_OFF "
CDC = "5740"
DFU = "df11"


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def digest(data):
    return hashlib.sha256(data).hexdigest()


CAPABILITIES = {
    b"timing": (),
    b"offsets": (b"PHASES DISCONNECTED MEASURE OFFSETS", b"ADC_OFFSET state="),
    b"pulse": (
        b"CHECK TIMER B",
        b"CHECK TIMER C",
        b"ONE PULSE A TO B",
        b"ONE PULSE A TO C",
    ),
    b"servo": (b"KEEP ", b"STOP", b"FEEDBACK_LOST"),
    b"foc": (
        b"CHECK FOC GATE OFF",
        b"ONE FOC POSITIVE UNLOADED SECURED",
        b"ONE FOC NEGATIVE UNLOADED SECURED",
        b"FOC next=",
        b"FOC_ZERO",
        b"FOC_MOTION",
    ),
    b"polarity": (
        b"CHECK POLARITY GATE OFF",
        b"ONE POLARITY A TO BC UNLOADED SECURED",
        b"POLARITY next=",
        b"POLARITY_ZERO",
        b"POLARITY_MOTION",
    ),
    b"align": (
        b"CHECK ALIGN GATE OFF",
        b"ONE ALIGN BRAKE UNLOADED SECURED",
        b"ALIGN next=",
        b"ALIGN_ROW ",
        b"ALIGN_ZERO",
    ),
    b"pwm": (
        b"CHECK PWM GATE OFF",
        b"ONE PWM A TO B UNLOADED SECURED",
        b"PWM next=",
        b"PWM_ZERO",
    ),
}


def validated_payload(blob):
    """Check the common F405 image bounds, DFU suffix and reset vectors."""
    raw, suffix = blob[:-16], blob[-16:]
    require(2 * 16384 < len(raw) <= SECTORS, "Expected three flash sectors")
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


def validate(
    blob,
    offsets=False,
    *,
    pulse=False,
    pwm=False,
    align=False,
    polarity=False,
    foc=False,
    servo=False,
):
    """Match the requested bench image. Checksum detects damage, not origin."""
    raw = validated_payload(blob)
    selected = [
        key
        for key, enabled in (
            (b"offsets", offsets),
            (b"pulse", pulse),
            (b"pwm", pwm),
            (b"align", align),
            (b"polarity", polarity),
            (b"foc", foc),
            (b"servo", servo),
        )
        if enabled
    ]
    require(len(selected) <= 1, "Conflicting image capabilities")
    kind = selected[0] if selected else b"timing"
    require(
        not any(old in raw for old in (b"RUN CONTINUOUS ", b"RUN SERVO ", b"SERVO1 ")),
        "Unexpected legacy servo command set",
    )
    servo_commands = {
        prefix + tag
        for prefix in (b"TEST ", b"RUN ")
        for tag in (
            b"SERVO2 ",
            b"SERVO3 ",
            b"SERVO4 ",
            b"SERVO5 ",
            b"SERVO6 ",
            b"SERVO7 ",
        )
        if prefix + tag in raw
    }
    require(
        servo_commands
        in (
            {b"TEST SERVO2 ", b"RUN SERVO2 "},
            {b"TEST SERVO3 ", b"RUN SERVO3 "},
            {b"TEST SERVO4 ", b"RUN SERVO4 "},
            {b"TEST SERVO5 ", b"RUN SERVO5 "},
            {b"TEST SERVO6 ", b"RUN SERVO6 "},
            {b"TEST SERVO7 ", b"RUN SERVO7 "},
        )
        if servo
        else not servo_commands,
        "Unexpected servo command set",
    )
    for candidate, tokens in CAPABILITIES.items():
        require(
            (MARKER + candidate + b"\0" in raw) == (candidate == kind),
            "Unexpected image marker",
        )
        for token in tokens:
            require((token in raw) == (candidate == kind), "Image capability mismatch")
    require(
        b"ENTER DFU" in raw and b"ADC_RUN n=" in raw and b"UNLOADED TEST" not in raw,
        "Expected a matching DFU-enabled bench image",
    )
    return kind


def validate_port(port):
    require(re.fullmatch(r"[0-9]+-[0-9]+(?:\.[0-9]+)*", port), "Invalid USB port")


@dataclass(frozen=True)
class Board:
    port: str
    serial: str
    product: str = "GENERIC_F405RGTX CDC in FS Mode"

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
            mode == CDC and get("product") == self.product,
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
    # Allow first enrollment only on the running F405 CDC application.
    validate_port(port)
    board = Board(port, (USB / port / "serial").read_text().strip())
    board.node(CDC)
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


def handshake(board, expected=None, manual=False):
    """Only a fresh gate-off marker can authorize the exact reset line."""
    with serial_port(board) as fd:
        end = time.monotonic() + 5
        pending = b""
        ready = live = False
        halt = None
        while time.monotonic() < end:
            if not select.select([fd], [], [], 0.2)[0]:
                continue
            block = os.read(fd, 4096)
            require(block, "Serial disconnected")
            lines = (pending + block).split(b"\n")
            pending = lines.pop()[-256:]
            for line in lines:
                line = line.rstrip(b"\r")
                if line.startswith(b"ADC_HALT "):
                    halt = line.decode("ascii", "replace")
                    if expected and not manual:
                        raise ValueError(halt)
                if line.startswith(b"GATE_OFF frame=") and b" status=OK " in line:
                    live = True
                if line.startswith(MARKER) and line[len(MARKER) :] in CAPABILITIES:
                    require(
                        expected is None or line == MARKER + expected,
                        "Wrong application after flash",
                    )
                    ready = True
            if ready and expected is None:
                # Invalidate any truncated command before sending the reset.
                cmd = b"!\nENTER DFU\n"
                require(os.write(fd, cmd) == len(cmd), "Incomplete DFU request")
                # Keep CDC open (DTR asserted) until the firmware has polled
                # the command. The loader checks the new USB identity next.
                time.sleep(0.3)
                return
            if ready and (live or manual):
                if halt:
                    print(halt)
                print(
                    "Application returned",
                    expected.decode(),
                    "live encoder" if live else "serial only",
                )
                return
        raise ValueError(
            "Missing gate-off update marker or live telemetry. Check the application and J4."
        )


def tool_path():
    installed = shutil.which("dfu-util")
    if installed:
        return Path(installed)
    local = Path("build/xdrive-spi/dfu/dfu-util-static").resolve()
    if not local.is_file():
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

    def read(self, path, leave=False):
        size = 2048 if leave else FLASH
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


def flash(loader, folder, expected, blob):
    before = folder / "before.bin"
    prior = loader.read(before)
    require(
        len(prior) == FLASH and digest(prior) == expected,
        "Unexpected installed firmware. No write.",
    )
    image = folder / "image.bin"
    save(image, blob)
    save(
        folder / "SHA256SUMS",
        f"{expected}  before.bin\n{digest(blob)}  image.bin\n".encode(),
    )
    for path in (before, folder, folder.parent):
        fd = os.open(path, os.O_RDONLY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)
    require(
        before.read_bytes() == prior and image.read_bytes() == blob,
        "Backup verification failed",
    )
    print("Verified full backup", folder, flush=True)
    loader.program(image)
    after = loader.read(folder / "verified-flash.bin")
    raw = blob[:-16]
    require(
        after == raw.ljust(SECTORS, b"\xff") + prior[SECTORS:],
        "Flash verification failed. Remain in DFU.",
    )
    checksum = digest(after)
    with (folder / "SHA256SUMS").open("a") as f:
        print(checksum, " verified-flash.bin", file=f)
    save(folder / "next", checksum.encode())
    (folder / "next").replace(BACKUPS / "last-verified")
    print("Readback verified", checksum, flush=True)
    loader.read(folder / "start-vector.bin", leave=True)


def update(
    board,
    path,
    manual,
    offsets,
    expected,
    *,
    pulse=False,
    pwm=False,
    align=False,
    polarity=False,
    foc=False,
    servo=False,
):
    blob = path.read_bytes()
    kind = validate(
        blob,
        offsets,
        pulse=pulse,
        pwm=pwm,
        align=align,
        polarity=polarity,
        foc=foc,
        servo=servo,
    )
    require(not manual or kind == b"timing", "Bootstrap with the timing image")
    tool = tool_path()
    print("Selected", kind.decode(), digest(blob), flush=True)
    BACKUPS.mkdir(mode=0o700, exist_ok=True)
    with (BACKUPS / "update.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if not expected:
            expected = (BACKUPS / "last-verified").read_text().strip()
        require(
            re.fullmatch("[0-9a-f]{64}", expected), "Invalid installed flash SHA256"
        )
        if not manual:
            handshake(board)
        loader = Loader(board, tool)
        folder = Path(
            tempfile.mkdtemp(prefix=time.strftime("%Y%m%d-%H%M%S-"), dir=BACKUPS)
        )
        flash(loader, folder, expected, blob)
        handshake(board, kind, manual)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("pair").add_argument("port", help="USB topology, e.g. 1-3")
    commands.add_parser("status")
    install = commands.add_parser("update")
    install.add_argument("image", type=Path)
    install.add_argument(
        "--manual", action="store_true", help="already in DFU with J4 unplugged"
    )
    capability = install.add_mutually_exclusive_group()
    capability.add_argument(
        "--offsets",
        action="store_true",
        help="explicitly select the offset-capable image",
    )
    capability.add_argument(
        "--pulse",
        action="store_true",
        help="select the phase pulse image, with motor leads disconnected for the update",
    )
    capability.add_argument(
        "--pwm",
        action="store_true",
        help="select the bounded PWM image, with motor leads disconnected for the update",
    )
    capability.add_argument(
        "--align",
        action="store_true",
        help="select the hand-turn alignment image, with motor leads disconnected for the update",
    )
    capability.add_argument(
        "--polarity",
        action="store_true",
        help="select the fixed-vector polarity test image",
    )
    capability.add_argument(
        "--foc",
        action="store_true",
        help="select the bounded three-phase current test image",
    )
    capability.add_argument(
        "--servo",
        action="store_true",
        help="select the supervised SimpleFOC bench image",
    )
    install.add_argument(
        "--from-sha256", help="known SHA256 of the full installed 1 MiB"
    )
    args = parser.parse_args()
    os.umask(0o077)
    try:
        if args.command == "pair":
            pair(args.port)
        elif args.command == "status":
            board = paired()
            print("Paired XDrive on", board.port, board.wait(CDC, 2))
        else:
            update(
                paired(),
                args.image,
                args.manual,
                args.offsets,
                args.from_sha256,
                pulse=args.pulse,
                pwm=args.pwm,
                align=args.align,
                polarity=args.polarity,
                foc=args.foc,
                servo=args.servo,
            )
    except (ValueError, OSError, subprocess.TimeoutExpired) as exc:
        parser.exit(1, f"XDrive update stopped. {exc}\n")


if __name__ == "__main__":
    main()
