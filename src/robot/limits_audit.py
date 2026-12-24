"""Find literal thresholds outside limits.toml and list the marked exceptions.

Firmware: a comparison, range, clamp or constant built from a numeric
literal other than 0, 1 or 2 must carry `// fixed:` (a limit that stays in
code) or `// unit:` (a conversion or structural constant), on its line or
alone on the line above. Python and JavaScript motor code may not compare
against such a literal at all, apart from the same markers. Run as a module
to rewrite firmware/rust/limits.md, with --check to only verify it.
"""

import argparse
import ast
import io
import re
import sys
import tokenize
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
FIRMWARE = ROOT / "firmware/rust"
DOC = FIRMWARE / "limits.md"
# Generated from pendulum.toml by mise run balance-design.
GENERATED = {"src/balance_coefficients.rs"}
PYTHON = [
    "src/robot/firmware_limits.py",
    "src/robot/rust_report.py",
    "src/robot/rust_flash.py",
    "src/robot/control/balance_design.py",
    "src/robot/dashboard/learning_settings.py",
    "src/robot/dashboard/motor.py",
    "src/robot/dashboard/motor_experiment.py",
    "src/robot/dashboard/motor_fit.py",
    "src/robot/dashboard/motor_policy.py",
    "src/robot/dashboard/motor_schema.py",
    "src/robot/dashboard/observer.py",
    "src/robot/dashboard/pendulum_fit.py",
]
SCRIPTS = [
    "src/robot/dashboard/motor.js",
    "src/robot/dashboard/motor-learning.js",
    "src/robot/dashboard/motor-settings.js",
    "src/robot/dashboard/motor-experiment.js",
]
ALLOWED = {0, 1, 2}
# Half and whole turns in degrees are geometry, not limits.
PYTHON_ALLOWED = ALLOWED | {180, 360}

# A decimal or integer literal, not part of a name, a field index or a range.
NUM = (
    r"(?<!\w)(?<!\d\.)(\d[\d_]*(?:\.(?!\.)\d*)?(?:e-?\d+)?)"
    r"(?:_?[iuf](?:8|16|32|64|size))?(?!\w)"
)
OP = r"(?<![=!<>\-])(?:==|!=|<=|>=|<|>)(?![<>=])"
PATTERNS = [
    re.compile(OP + r"\s*-?" + NUM),
    re.compile(NUM + r"\s*" + OP),
    re.compile(NUM + r"\s*\.\.=?"),
    re.compile(r"\.\.=?\s*-?" + NUM),
    re.compile(r"\.(?:min|max|clamp)\(\s*-?" + NUM),
    re.compile(r"\.clamp\([^,]+,\s*-?" + NUM),
    re.compile(
        r"^\s*(?:pub(?:\(crate\))?\s+)?(?:const|static)\s+\w+\s*:[^=]+=\s*-?" + NUM
    ),
]
SCRIPT_PATTERNS = PATTERNS[:2] + [re.compile(r"Math\.(?:min|max)\(\s*-?" + NUM)]
MARK = re.compile(r"//\s*(fixed|unit):\s*(.+)$")


def literal(text):
    value = float(text.replace("_", ""))
    return value not in ALLOWED


def strip(code):
    code = re.sub(r'"(?:\\.|[^"\\])*"', '""', code)
    code = re.sub(r"`(?:\\.|[^`\\])*`", "``", code)
    code = re.sub(r"0x[0-9a-fA-F_]+", "H", code)
    # Bit masks and shifts are register fields, not thresholds.
    code = re.sub(r"(?:[&|^]|<<|>>)\s*\(?\d+(?:\s*<<\s*\d+)?\)?", " M", code)
    return re.sub(r"\[[^\[\]]*\.\.[^\[\]]*\]", "[]", code)


def scan_lines(path, patterns, rel):
    """Yield (kind, rel, line number, note, code) per marked or offending line."""
    pending = None
    for n, raw in enumerate(path.read_text().splitlines(), 1):
        stripped = raw.strip()
        if stripped.startswith("//"):
            match = MARK.match(stripped)
            pending = match.groups() if match else pending
            continue
        code, _, comment = raw.partition("//")
        match = MARK.search("//" + comment) if comment else None
        mark = match.groups() if match else pending
        if stripped:
            pending = None
        code = strip(code)
        hit = "::<" not in code and any(
            literal(m.group(1)) for p in patterns for m in p.finditer(code)
        )
        if mark:
            yield mark[0], rel, n, mark[1].strip(), raw.partition("//")[0].strip()
        elif hit:
            yield "unmarked", rel, n, "", stripped


def firmware():
    files = sorted((FIRMWARE / "src").glob("*.rs")) + sorted(
        (FIRMWARE / "board").glob("*.rs")
    )
    for path in files:
        rel = path.relative_to(FIRMWARE).as_posix()
        if rel not in GENERATED:
            yield from scan_lines(path, PATTERNS, rel)


def number(node):
    if isinstance(node, ast.UnaryOp) and isinstance(node.op, ast.USub):
        node = node.operand
    return (
        isinstance(node, ast.Constant)
        and type(node.value) in (int, float)
        and node.value not in PYTHON_ALLOWED
    )


def python(rel):
    """Yield marked lines and unmarked literal comparisons or module constants."""
    source = (ROOT / rel).read_text()
    marks = {}
    for tok in tokenize.generate_tokens(io.StringIO(source).readline):
        match = re.match(r"#\s*(fixed|unit):\s*(.+)$", tok.string)
        if tok.type == tokenize.COMMENT and match:
            marks[tok.start[0]] = match.groups()
    lines = source.splitlines()
    tree = ast.parse(source)
    nodes = [n for n in ast.walk(tree) if isinstance(n, ast.Compare)]
    nodes += [n for n in tree.body if isinstance(n, ast.Assign) and number(n.value)]
    seen = set()
    for node in nodes:
        span = range(node.lineno, node.end_lineno + 1)
        found = [marks[n] for n in span if n in marks]
        literal = isinstance(node, ast.Assign) or any(
            number(x) for x in [node.left, *node.comparators]
        )
        if found:
            for n in span:
                if n in marks and n not in seen:
                    seen.add(n)
                    kind, note = marks[n]
                    yield kind, rel, n, note.strip(), code(lines[n - 1])
        elif literal:
            yield "unmarked", rel, node.lineno, "", ast.unparse(node)
    for n, (kind, note) in marks.items():
        if n not in seen:
            yield kind, rel, n, note.strip(), code(lines[n - 1])


def code(line):
    return line.partition("#")[0].strip()


def host():
    for rel in PYTHON:
        yield from python(rel)


def violations():
    found = [f for f in firmware() if f[0] == "unmarked"]
    found.extend(f for f in host() if f[0] == "unmarked")
    for rel in SCRIPTS:
        found.extend(
            f
            for f in scan_lines(ROOT / rel, SCRIPT_PATTERNS, rel)
            if f[0] == "unmarked"
        )
    return found


def document():
    entries = list(firmware())
    checks = list(host())

    def table(kind, heading, rows=entries, base=""):
        lines = [
            f"| [{rel.removeprefix(base)}]({link(rel, base)}) | {note} | "
            f"`{code.replace('|', '\\|')}` |"
            for k, rel, _, note, code in rows
            if k == kind
        ]
        return [f"| File | {heading} | Code |", "|---|---|---|", *lines]

    def link(rel, base):
        return "../../" + rel if base else rel

    return "\n".join(
        [
            "# XDrive limits",
            "",
            "Every limit you can change is in [limits.toml](limits.toml). Edit it,",
            "run `mise run firmware-rust` and flash. The board reports the file's",
            "CRC and the dashboard refuses to start a run until it matches. The",
            "dashboard reads the same file, and its errors name the key to raise.",
            "",
            "Operator settings below those ceilings live in",
            "[motor.toml](../../motor-control/motor.toml) and the dashboard-written",
            "`motor-control/learning.toml`.",
            "",
            "Everything below is generated by `mise run limits-audit`",
            "from `// fixed:` and `// unit:` comments in the firmware. Tests fail if",
            "a comparison, range or constant uses an unmarked numeric literal, or",
            "if this file is stale. The controller gains in",
            "[balance_coefficients.rs](src/balance_coefficients.rs) are generated",
            "from `motor-control/pendulum.toml` by `mise run balance-design`.",
            "",
            "## Limits fixed in code",
            "",
            "Changing one of these needs a code change, not just a TOML edit.",
            "",
            *table("fixed", "Limit"),
            "",
            "## Constants that are not limits",
            "",
            "Unit conversions, hardware facts and waveform shapes.",
            "",
            *table("unit", "Meaning"),
            "",
            "## Dashboard and updater checks fixed in code",
            "",
            "Host-only sanity checks on host settings. None restates a firmware",
            "limit, and every other dashboard bound comes from limits.toml or",
            "motor.toml.",
            "",
            *table("fixed", "Check", checks, "src/robot/"),
            "",
        ]
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    found = violations()
    for _, rel, n, _, code in found:
        print(f"{rel}:{n}: unmarked literal threshold: {code}", file=sys.stderr)
    text = document()
    if args.check:
        if DOC.read_text() != text:
            print("firmware/rust/limits.md is stale", file=sys.stderr)
            sys.exit(1)
    else:
        DOC.write_text(text)
    sys.exit(1 if found else 0)


if __name__ == "__main__":
    main()
