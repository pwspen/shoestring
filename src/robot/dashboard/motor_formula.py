"""Compile a restricted arithmetic expression to finite, signed 1 kHz targets."""

import ast
import hashlib
import json
import math
import zlib
from dataclasses import dataclass

import numpy as np

from robot import protocol
from robot.dashboard import motor_schema
from robot.dashboard.motor_fields import MODES
from robot.xdrive import require

BINARY = {
    ast.Add: np.add,
    ast.Sub: np.subtract,
    ast.Mult: np.multiply,
    ast.Div: np.divide,
    ast.Pow: np.power,
    ast.Mod: np.remainder,
    ast.Lt: np.less,
    ast.LtE: np.less_equal,
    ast.Gt: np.greater,
    ast.GtE: np.greater_equal,
    ast.Eq: np.equal,
    ast.NotEq: np.not_equal,
}
FUNCTIONS = {
    "sin": (1, np.sin),
    "cos": (1, np.cos),
    "abs": (1, np.abs),
    "exp": (1, np.exp),
    "sqrt": (1, np.sqrt),
    "sign": (1, np.sign),
    "min": (2, np.minimum),
    "max": (2, np.maximum),
    "where": (3, np.where),
}


def evaluate(expression, ms):
    """Only visit explicitly allowed nodes. No eval, Python objects or user code."""
    require(
        isinstance(expression, str) and 0 < len(expression) <= motor_schema.EXPRESSION,
        f"Enter a formula up to {motor_schema.EXPRESSION} characters.",
    )
    t = np.arange(ms, dtype=float) / 1000
    names = {"t": t, "T": ms / 1000, "pi": math.pi}

    def visit(node):
        if isinstance(node, ast.Constant) and type(node.value) in (float, int):
            v = float(node.value)
            require(math.isfinite(v), "Use finite numbers.")
            return v
        if isinstance(node, ast.Name) and node.id in names:
            return names[node.id]
        if isinstance(node, ast.UnaryOp) and isinstance(node.op, (ast.USub, ast.UAdd)):
            return (-1.0 if isinstance(node.op, ast.USub) else 1.0) * visit(
                node.operand
            )
        if isinstance(node, ast.BinOp) and type(node.op) in BINARY:
            return BINARY[type(node.op)](visit(node.left), visit(node.right))
        if (
            isinstance(node, ast.Compare)
            and len(node.ops) == 1
            and type(node.ops[0]) in BINARY
        ):
            return BINARY[type(node.ops[0])](
                visit(node.left), visit(node.comparators[0])
            )
        if (
            isinstance(node, ast.Call)
            and isinstance(node.func, ast.Name)
            and node.func.id in FUNCTIONS
        ):
            count, fn = FUNCTIONS[node.func.id]
            require(
                not node.keywords and len(node.args) == count,
                f"{node.func.id} takes {count} arguments.",
            )
            return fn(*(visit(a) for a in node.args))
        raise ValueError("Use t, T, pi and the listed math operations.")

    try:
        tree = ast.parse(expression.strip().replace("^", "**"), mode="eval")
        require(sum(1 for _ in ast.walk(tree)) <= 192, "Simplify the formula.")
        with np.errstate(over="raise", divide="raise", invalid="raise", under="ignore"):
            values = np.broadcast_to(np.asarray(visit(tree.body), dtype=float), t.shape)
        require(np.isfinite(values).all(), "Formula must be finite throughout.")
        return values
    except SyntaxError as exc:
        raise ValueError(
            f"Check formula syntax near column {exc.offset or 1}."
        ) from exc
    except (ArithmeticError, TypeError, RecursionError) as exc:
        raise ValueError(
            "Check division, powers and function arguments over the full duration."
        ) from exc


@dataclass
class Profile:
    metadata: dict
    settings: dict
    raw: bytes
    header: str
    identity: str
    words: np.ndarray
    streamed: bool  # the server sends each value, for impedance
    angular: bool  # degrees, not current or speed
    looped: bool  # starts over at the end until the run stops

    def at(self, ms):
        """Wire value at a time since drive began. The last one holds, or the
        loop starts over."""
        count = len(self.words)
        index = ms % count if self.looped else min(ms, count - 1)
        return int(self.words[index]) * self.metadata["quantum"]

    def chunks(self):
        # A DATA line fits in the foreground USB line buffer including the index.
        for index in range(0, len(self.raw), 240):
            yield f"DATA {index // 2} {self.raw[index : index + 240].hex()}"

    def check(self, settings):
        require(
            all(settings.get(k) == v for k, v in self.settings.items()),
            "Formula settings changed. Preview and check again.",
        )


def compile_profile(schema, data):
    require(isinstance(data, dict), "Expected a formula.")
    name = data.get("mode")
    require(isinstance(name, str) and name in MODES, "Select a formula mode.")
    unit = data.get("unit")
    require(unit in MODES[name].units, "Check formula units.")
    values = data.get("settings")
    require(isinstance(values, dict), "Expected drive settings.")
    mode = MODES[name].wire
    limit_key = {"°": "travel", "rpm": "speed"}.get(unit, "peak")
    angular = unit == "°"
    keys = ["duration", limit_key]
    if name == "velocity":
        keys.append("ramp")
    for key in keys:
        motor_schema.check(schema, key, values.get(key), values)
    ms = values["duration"]
    require(
        0 < ms <= schema["firmware"]["trajectory"]["samples"],
        "Set a positive drive time within the profile memory.",
    )
    looped = data.get("loop", False)
    require(
        type(looped) is bool and not (looped and name == "learn"),
        "This formula cannot loop.",
    )
    limit = values[limit_key]
    if name == "velocity":
        limit = min(limit, schema["firmware"]["motion"]["speed_trip_mrpm"])
    expression = data.get("expression")
    factor = 1000.0
    info = {"expression": expression, "unit": unit}
    if unit == "N·m":
        gain = schema["hardware"]["values"]["nm_a"]
        require(
            gain > 0 and data.get("nm_a") == gain, "Hardware N·m/A changed. Reload."
        )
        info.update(nm_a=gain, measured="nm_a" in schema["hardware"]["measured"])
        factor /= gain
    with np.errstate(over="ignore"):
        requested = evaluate(expression, ms) * factor
    peak = float(np.max(np.abs(requested)))
    require(
        peak < limit if angular else peak <= limit,
        f"Target reaches {peak / factor:g} {unit}. Check {limit_key} ({limit / factor:g} {unit}).",
    )
    quantum = max(1, math.ceil(peak / np.iinfo(np.int16).max))
    words = np.rint(requested / quantum).astype("<i2")
    actual = words.astype(float) * quantum
    top = np.max(np.abs(actual))
    require(
        top < limit if angular else top <= limit,
        "Rounded targets exceed the selected limit.",
    )
    raw = words.tobytes()
    info.update(quantum=quantum, checksum=zlib.crc32(raw))
    header = protocol.encode("trajectory", dict(info, mode=mode, duration=ms))
    settings = {k: values[k] for k in keys} | {"mode": mode, "goal": 0}
    if looped:
        # On the wire, no time limit means repeat.
        settings["duration"] = 0
        info["loop_ms"] = ms
    identity = hashlib.sha256(
        json.dumps([settings, info], sort_keys=True).encode()
    ).hexdigest()
    profile = Profile(
        info,
        settings,
        raw,
        header,
        identity,
        words,
        streamed=name == "impedance",
        angular=angular,
        looped=looped,
    )
    return profile, actual, factor


def preview(schema, data):
    profile, actual, factor = compile_profile(schema, data)
    name = data["mode"]
    limited = actual.copy()
    if not profile.angular:
        delta = (
            profile.settings["ramp"] / 1000
            if name == "velocity"
            else schema["firmware"]["motion"]["slew_ma_per_ms"]
        )
        last = 0.0
        for i, v in enumerate(actual.tolist()):
            last = limited[i] = min(last + delta, max(last - delta, v))
    changed = np.abs(actual - limited) > 1e-8
    # Retain extrema in every display bin, including single-tick pulses.
    indices = {0, len(actual) - 1}
    for signal in (actual, limited):
        width = math.ceil(len(signal) / 240)
        for i in range(0, len(signal), width):
            chunk = signal[i : i + width]
            indices.update((i + int(chunk.argmin()), i + int(chunk.argmax())))
    # Preserve the vertical edges of short pulses in longer profiles.
    for i in tuple(indices):
        if i:
            indices.add(i - 1)
        if i + 1 < len(actual):
            indices.add(i + 1)
    return {
        "identity": profile.identity,
        "limited_ms": int(changed.sum()),
        "points": [
            [i, float(actual[i] / factor), float(limited[i] / factor)]
            for i in sorted(indices)
        ],
        "resolution": profile.metadata["quantum"] / factor,
    }
