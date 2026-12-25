"""Prepare a private release offline. Only an explicit deployment can touch USB."""

import hashlib
import logging
import os
import secrets
import subprocess
import tempfile
import threading
from pathlib import Path

from robot import rust_build, rust_flash
from robot.control import balance_design, pendulum
from robot.dashboard import hardware, motor_schema
from robot.dashboard.swing_plans import Plans
from robot.xdrive import require

LOGGER = logging.getLogger(__name__)
ROOT = Path(__file__).resolve().parents[3]
BOARD = ROOT / "firmware/rust"


def inputs():
    """Snapshot only build inputs, excluding target directories and recordings."""
    files = {
        path.relative_to(BOARD): path.read_bytes()
        for pattern in (
            "*.toml",
            "Cargo.lock",
            "*.sh",
            "build.rs",
            "board/*.rs",
            "src/*.rs",
        )
        for path in BOARD.glob(pattern)
    }
    raw = motor_schema.BALANCE_PATH.read_bytes()
    digest = hashlib.sha256(raw)
    for path, data in sorted(files.items()):
        digest.update(str(path).encode())
        digest.update(hashlib.sha256(data).digest())
    return raw, files, digest.hexdigest()


def build(files, source):
    with tempfile.TemporaryDirectory(prefix="rig-") as name:
        root = Path(name)
        for path, data in files.items():
            dest = root / path
            dest.parent.mkdir(exist_ok=True)
            dest.write_bytes(data)
            if dest.suffix == ".sh":
                dest.chmod(0o700)
        (root / "src/balance_coefficients.rs").write_text(source)
        result = subprocess.run(
            ["mise", "exec", "--", "sh", root / "build-board.sh", root],
            cwd=ROOT,
            env={**os.environ, "CARGO_TARGET_DIR": str(root / "target")},
            check=False,
            capture_output=True,
            text=True,
            timeout=600,
        )
        require(result.returncode == 0, "Build failed. " + result.stderr[-800:])
        elf = root / "target" / rust_build.TARGET / "release/bench"
        return rust_build.package(rust_build.flash_bytes(elf))


def simulate(raw, values, progress, knots=None, balance_ms=None, check_batch=None):
    cfg, params = balance_design.assembly(raw, values)
    a = cfg["assembly"]
    require(
        not a.get("bias_nm") and not a.get("hinge_damping_nm_s"),
        "Bias and hinge damping are replay inputs only. Firmware cannot model them.",
    )
    progress(message="Planning and testing swing-up from hanging…")
    _, cases, _ = balance_design.plan(
        raw, values, knots, balance_ms, check_batch=check_batch
    )
    progress(swing=cases, trials=cfg["simulation"]["trials"])
    source = balance_design.source(raw, values, knots, balance_ms)
    results = {}
    for condition in cfg["conditions"]:
        name = condition["name"]
        progress(message=f"Simulating {name}…")
        result = pendulum.simulate(cfg, params[None], condition, False, fuse=True)[0]
        results[name] = result
        progress(results=results.copy(), trials=cfg["simulation"]["trials"])
    return source


class Controller:
    """One job per dashboard, serialized with hardware edits and USB sessions."""

    def __init__(self, motor):
        self.motor = motor
        self.state = {"phase": "idle"}
        self.prepared = None

    def progress(self, **fields):
        with self.motor.lock:
            self.state = self.state | fields

    def available(self):
        require(self.motor.port is None, "Disconnect the dashboard USB session first.")
        require(
            self.state["phase"] not in ("preparing", "deploying"), "Controller busy."
        )

    def edit(self, data):
        """Change the installed hardware. New links also prepare their firmware."""
        with self.motor.lock:
            self.available()
            hardware.edit(data, motor_schema.load()["hardware"])
            installed = motor_schema.load()["hardware"]
            self.prepared = None
            self.state = {"phase": "idle"}
            if data["action"] == "save" and not installed["matches"]:
                self.start(installed)
            return installed

    def start(self, rig):
        self.prepared = None
        self.state = {
            "phase": "preparing",
            "version": rig["version"],
            "message": "Calculating controller…",
        }
        threading.Thread(target=self.prepare, args=(rig,), daemon=True).start()

    def request(self, data):
        with self.motor.lock:
            self.available()
            rig = motor_schema.load()["hardware"]
            require(
                isinstance(data, dict) and data.get("version") == rig["version"],
                "Hardware changed. Reload the page.",
            )
            require(
                rig["kind"] == hardware.PENDULUM,
                "Only the double pendulum needs its own firmware.",
            )
            if data.get("action") == "deploy":
                require(
                    self.state["phase"] == "ready"
                    and data.get("ticket") == self.state["ticket"]
                    and data["version"] == self.state["version"]
                    and data.get("unloaded") is True,
                    "Confirm the current unloaded bench update.",
                )
                blob, design, fingerprint = self.prepared
                plans = Plans(motor_schema.BALANCE_PATH.read_bytes(), rig)
                require(
                    plans.design(plans.best) == design,
                    "Saved swing changed. Prepare again.",
                )
                require(
                    inputs()[2] == fingerprint, "Build inputs changed. Prepare again."
                )
                # Invalidate even a previous installation of this same design.
                # A service restart during flash must leave powered use blocked.
                hardware.record_board(rig, "pending")
                self.prepared = None
                self.motor.deploying = True
                self.progress(
                    phase="deploying",
                    message="Installing and verifying. Keep clear and leave power and USB connected.",
                    ticket=None,
                )
                threading.Thread(
                    target=self.deploy, args=(rig, blob, design), daemon=False
                ).start()
            else:
                require(data.get("action") == "prepare", "Unknown controller action.")
                self.start(rig)
            return self.state

    def prepare(self, rig):
        try:
            raw, files, fingerprint = inputs()
            plans = Plans(raw, rig)
            winner = plans.best
            design = plans.design(winner)
            cfg, _ = balance_design.assembly(raw, plans.values)
            self.progress(
                seed=winner.seed,
                design=design,
                catch=winner.catch_ms,
                duration=winner.duration(cfg),
            )
            source = simulate(
                raw,
                plans.values,
                self.progress,
                winner.knots,
                winner.balance_ms,
                plans.check_batch(False),
            )
            self.progress(message="Building and checking the firmware image…")
            blob = build(files, source)
            with self.motor.lock:
                require(
                    inputs()[2] == fingerprint
                    and Plans(raw, rig).best == winner
                    and motor_schema.load()["hardware"]["version"] == rig["version"],
                    "Inputs changed. Prepare again.",
                )
                self.prepared = blob, design, fingerprint
                self.progress(
                    phase="ready",
                    ticket=secrets.token_urlsafe(),
                    design=design,
                    message="Firmware ready. Review the swing-up and catch simulations before deploying.",
                )
        except Exception as exc:
            LOGGER.exception("Controller preparation failed")
            self.progress(phase="failed", message=f"Preparation stopped. {exc}")

    def deploy(self, rig, blob, design):
        try:
            rust_flash.install(prepared=(blob, design))
            hardware.record_board(rig, design)
            self.progress(
                phase="verified",
                message="Board verified with gates off. Reconnect and rehearse before use.",
            )
        except Exception as exc:
            LOGGER.exception("Controller installation failed")
            self.progress(
                phase="failed",
                unverified=True,
                message=f"Deployment stopped. Check the board before any further action. {exc}",
            )
        finally:
            with self.motor.lock:
                self.motor.deploying = False
