"""No literal thresholds outside limits.toml, and the generated list is current."""

import re
import tomllib
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from robot import limits_audit as audit


class LimitsAuditTest(unittest.TestCase):
    def test_repository_has_no_unmarked_thresholds(self):
        found = [f"{rel}:{n}: {code}" for _, rel, n, _, code in audit.violations()]
        self.assertEqual(found, [], "Move these into firmware/rust/limits.toml")

    def test_generated_list_is_current(self):
        self.assertEqual(
            audit.DOC.read_text(),
            audit.document(),
            "Run uv run python -m robot.limits_audit",
        )

    def test_every_limit_reaches_the_firmware(self):
        limits = tomllib.loads((audit.FIRMWARE / "limits.toml").read_text())
        source = "".join(
            p.read_text()
            for folder in ("src", "board")
            for p in (audit.FIRMWARE / folder).glob("*.rs")
        )
        for section, keys in limits.items():
            for key in keys:
                with self.subTest(f"{section}.{key}"):
                    self.assertRegex(source, rf"\b{key.upper()}\b")

    def scan(self, text, suffix=".rs"):
        folder = self.enterContext(TemporaryDirectory())
        path = Path(folder) / f"sample{suffix}"
        path.write_text(text)
        if suffix == ".py":
            return [f[0] for f in audit.python(str(path))]
        patterns = audit.PATTERNS if suffix == ".rs" else audit.SCRIPT_PATTERNS
        return [f[0] for f in audit.scan_lines(path, patterns, path.name)]

    def test_detects_new_literal_thresholds(self):
        for line in [
            "if peak > 200 {",
            "if 7000 <= peak {",
            "!(50..=7000).contains(&peak)",
            "for _ in 0..2048 {",
            "(c.peak + 0.45).min(7.)",
            "const LIMIT: u32 = 5;",
            "pub(crate) const RATE: f32 = 400.;",
        ]:
            with self.subTest(line):
                self.assertEqual(self.scan(line), ["unmarked"])
        for line in [
            "if peak > limits::run::PEAK_MA[1] {",
            "x & 4096 == 0",
            "uid[4..8]",
            "if count == 0 || count != 1 {",
            "let v: Vec::<u8, 256> = x;",
            "let y = self.0 == 2;",
        ]:
            with self.subTest(line):
                self.assertEqual(self.scan(line), [])

    def test_markers_list_the_exception(self):
        self.assertEqual(self.scan("if x > 24 { // fixed: why"), ["fixed"])
        self.assertEqual(self.scan("// unit: why\nconst N: usize = 4;"), ["unit"])

    def test_python_and_script_guards(self):
        self.assertEqual(self.scan("if x <= 7:\n    pass\n", ".py"), ["unmarked"])
        self.assertEqual(self.scan("LIMIT = 50\n", ".py"), ["unmarked"])
        self.assertEqual(self.scan("ok = x < 360 and y >= 1\n", ".py"), [])
        marked = self.scan("ok = x <= 1000  # fixed: why\n", ".py")
        self.assertEqual(marked, ["fixed"])
        self.assertEqual(self.scan("if (n > 4096) {", ".js"), ["unmarked"])
        self.assertEqual(self.scan("if (n > spec.trace_samples) {", ".js"), [])

    def test_document_names_every_marker(self):
        text = audit.document()
        for kind, rel, _, note, _ in audit.firmware():
            with self.subTest(rel=rel, note=note):
                self.assertIn(note, text)
                self.assertIn(kind, ("fixed", "unit"))
        self.assertTrue(re.search(r"\[limits\.toml\]\(limits\.toml\)", text))


if __name__ == "__main__":
    unittest.main()
