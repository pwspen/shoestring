"""USB console for one KB2040 force bench."""

import argparse
import json
import statistics
import time
from pathlib import Path

import serial
from serial.tools.list_ports import comports

SCALE = Path.home() / ".kb2040-force.json"


def port():
    matches = [
        p.device
        for p in comports()
        if (p.vid, p.pid, p.serial_number) == (0xC0DE, 0xCA11, "KB2040FORCE")
    ]
    if len(matches) != 1:
        raise SystemExit(f"Expected one KB2040 Force, found {matches}")
    return matches[0]


def command(link, text, on_sample=None):
    link.write((text + "\n").encode())
    deadline = time.monotonic() + 1
    while time.monotonic() < deadline:
        line = link.readline().decode().strip()
        if line.startswith("S ") and on_sample:
            on_sample(parse_sample(line))
        if line == "ERR":
            return None
        if line.startswith("OK "):
            _, servo, pos, mode, torque, error = line.split()
            if servo != text.split()[1]:
                raise ValueError("Unexpected servo reply")
            return f"id={servo} ticks={pos} mode={mode} torque={torque} error={error}"
    raise TimeoutError("No KB2040 reply")


def parse_sample(line):
    _, us, raw, servo, pos, error, *extra = line.split()
    sample = (int(us), None if raw == "-" else int(raw), servo, pos, error)
    if not extra:
        return sample
    load, torque = extra
    return (
        *sample,
        None if load == "-" else int(load) / 10,
        None if torque == "-" else int(torque) == 1,
    )


def samples(link):
    while True:
        line = link.readline()
        if not line:
            raise TimeoutError("No KB2040 telemetry")
        if line.startswith(b"S "):
            yield parse_sample(line.decode())


def valid(raw):
    return raw is not None and -8388608 < raw < 8388607


def calibrate(scale, values, grams):
    if not all(map(valid, values)):
        raise ValueError("Missing or saturated HX711 samples")
    center = statistics.median(values)
    noise = max(values) - min(values)
    if grams is None:
        return {
            **scale,
            "manual": True,
            "zero": center,
            "noise": noise,
        }
    if "zero" not in scale or not 0 < grams <= 5000:
        raise ValueError("Tare first and supply a mass in (0, 5000] grams")
    span = center - scale["zero"]
    if abs(span) <= 5 * max(noise, scale["noise"], 1):
        raise ValueError(
            "Signal too small or unstable. Check wiring, mounting and mass"
        )
    return {
        **scale,
        "manual": True,
        "zero": scale["zero"],
        "noise": scale["noise"],
        "newtons_per_count": 0.00980665 * grams / span,
    }


def reading(scale, raw):
    if raw is None:
        return "missing"
    if not valid(raw):
        return "saturated"
    if "newtons_per_count" not in scale:
        return "uncalibrated"
    return f"{(raw - scale['zero']) * scale['newtons_per_count']:z.4f} N"


def run(args, link):
    link.reset_input_buffer()
    if args.action == "scan":
        for servo in range(254):
            if reply := command(link, f"watch {servo}"):
                print(reply, flush=True)
        return
    if args.action in ("jog", "off"):
        text = f"{args.action} {args.id}"
        if args.action == "jog":
            text += f" {args.ticks}"
        reply = command(link, text)
        if not reply:
            raise SystemExit(
                "Servo command refused or unconfirmed. Check mechanism and power."
            )
        print(reply)
        return
    if not command(link, f"watch {args.id}"):
        print("Servo unavailable. Continuing with HX711.")
    command(link, f"bench {args.id}")
    scale = json.loads(SCALE.read_text()) if SCALE.exists() else {}
    stream = samples(link)
    if args.action == "stream":
        for us, raw, servo, pos, error, *extra in stream:
            load = extra[0] if extra else None
            print(
                f"{us} us raw={raw} force={reading(scale, raw)} id={servo} ticks={pos} error={error} load_pct={load}",
                flush=True,
            )
    else:
        values = [next(stream)[1] for _ in range(20)]
        scale = calibrate(scale, values, getattr(args, "grams", None))
        SCALE.write_text(json.dumps(scale) + "\n")
        print(SCALE, scale)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--id", type=int, default=1)
    subs = parser.add_subparsers(dest="action", required=True)
    for action in ("scan", "stream", "off", "tare"):
        subs.add_parser(action)
    subs.add_parser("calibrate").add_argument("grams", type=float)
    subs.add_parser("jog").add_argument("ticks", type=int)
    args = parser.parse_args()
    if not 0 <= args.id <= 253:
        parser.error("Expected servo ID 0 through 253")
    if args.action == "jog" and not 1 <= abs(args.ticks) <= 64:
        parser.error("Jog by 1 to 64 ticks in either direction")
    try:
        with serial.Serial(
            port(), 115200, timeout=1, write_timeout=1, exclusive=True
        ) as link:
            run(args, link)
    except KeyboardInterrupt:
        pass
    except (OSError, ValueError) as exc:
        raise SystemExit(str(exc)) from exc


if __name__ == "__main__":
    main()
