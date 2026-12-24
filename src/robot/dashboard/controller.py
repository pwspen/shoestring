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
from robot.dashboard import motor_schema, rig_settings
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


def simulate(raw, values, progress):
    cfg, params = balance_design.assembly(raw, values)
    a = cfg["assembly"]
    require(
        not a.get("bias_nm") and not a.get("hinge_damping_nm_s"),
        "Bias and hinge damping are replay inputs only. Firmware cannot model them.",
    )
    source = balance_design.source(raw, values)
    results = {}
    for condition in cfg["conditions"]:
        name = condition["name"]
        progress(message=f"Simulating {name}…")
        result = pendulum.simulate(cfg, params[None], condition, False, fuse=True)[0]
        results[name] = result
        progress(results=results.copy(), trials=cfg["simulation"]["trials"])
    matched = results["Matched"]
    require(
        not matched["lost"] and matched["wins"],
        "Matched simulation needs zero losses and at least one settled release.",
    )
    return source


class Controller:
    """One job per dashboard, serialized with rig saves and session acquisition."""

    def __init__(self, motor):
        self.motor = motor
        self.state = {"phase": "idle"}
        self.prepared = None

    def progress(self, **fields):
        with self.motor.lock:
            self.state = self.state | fields

    def request(self, data, *, save=False):
        with self.motor.lock:
            require(
                self.motor.port is None, "Disconnect the dashboard USB session first."
            )
            require(
                self.state["phase"] not in ("preparing", "deploying"),
                "Controller busy.",
            )
            rig = motor_schema.load()["rig"]
            if save:
                rig_settings.save(data, rig)
                rig = motor_schema.load()["rig"]
            else:
                require(
                    isinstance(data, dict) and data.get("version") == rig["version"],
                    "Rig changed. Reload the page.",
                )
            if not save and data.get("action") == "deploy":
                require(
                    self.state["phase"] == "ready"
                    and data.get("ticket") == self.state["ticket"]
                    and data["version"] == self.state["version"]
                    and data.get("unloaded") is True,
                    "Confirm the current unloaded bench update.",
                )
                blob, design, fingerprint = self.prepared
                require(
                    inputs()[2] == fingerprint, "Build inputs changed. Prepare again."
                )
                # Invalidate even a previous installation of this same design.
                # A service restart during flash must leave powered use blocked.
                rig_settings.write(rig | {"verified": "pending"})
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
                require(
                    save or data.get("action") == "prepare",
                    "Unknown controller action.",
                )
                self.prepared = None
                self.state = {
                    "phase": "preparing",
                    "version": rig["version"],
                    "message": "Calculating controller…",
                }
                threading.Thread(target=self.prepare, args=(rig,), daemon=True).start()
            return rig if save else self.state

    def prepare(self, rig):
        try:
            raw, files, fingerprint = inputs()
            values = rig["values"] if rig["values"] != rig["design"] else None
            design = balance_design.identity(raw, values)
            source = simulate(raw, values, self.progress)
            self.progress(message="Building and checking the firmware image…")
            blob = build(files, source)
            with self.motor.lock:
                require(
                    inputs()[2] == fingerprint
                    and motor_schema.load()["rig"]["version"] == rig["version"],
                    "Inputs changed. Prepare again.",
                )
                self.prepared = blob, design, fingerprint
                self.progress(
                    phase="ready",
                    ticket=secrets.token_urlsafe(),
                    design=design,
                    message="Firmware ready. Review the simulations before deploying.",
                )
        except Exception as exc:
            LOGGER.exception("Controller preparation failed")
            self.progress(phase="failed", message=f"Preparation stopped. {exc}")

    def deploy(self, rig, blob, design):
        try:
            rust_flash.install(prepared=(blob, design))
            rig_settings.record_verification(rig, design)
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
