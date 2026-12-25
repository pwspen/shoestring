"""Bounded history of dashboard RUN commands, separate from the USB loop."""

import json
import queue
import sqlite3
import threading
import time
from contextlib import closing
from dataclasses import asdict
from pathlib import Path
from uuid import uuid4

from robot.dashboard import hardware
from robot.dashboard.motor_fields import renamed
from robot.dashboard.motor_model import RodModel
from robot.xdrive import require

RUST_LOG_VERSION = 8
DATABASE = Path("motor-control/runs.sqlite3")


def upgrade(run):
    """Rename settings recorded before motor_fields.py. The snap period of a
    gravity sweep (mode 1) was logged as period."""
    settings = run.get("settings")
    if isinstance(settings, dict):
        mode = "gravity" if settings.get("mode") == 1 else None
        run["settings"] = renamed(settings, mode)
        if rig := run["settings"].pop("rig", None):
            run.setdefault("hardware", hardware.legacy(rig))
    # Recorded before hardware was, until someone assigns it.
    run.setdefault("hardware", None)
    return run


class RunLog:
    """One producer under the motor lock. Never wait for storage or a free slot."""

    def __init__(self, path):
        self.path = path
        self.pending = queue.Queue(maxsize=512)
        self.current = None
        self.model = None
        self.warning = ""
        self.last_capture = None
        self.worker = threading.Thread(target=self._writer, daemon=True)
        self.worker.start()

    def start(self, sample, settings, schema):
        self.finish("Incomplete")
        self.origin = time.monotonic()
        self.current = {
            "id": uuid4().hex,
            "started": time.time(),
            "run": sample.tick,
            "version": RUST_LOG_VERSION,
            "settings": settings.copy(),
            "hardware": hardware.snapshot(schema["hardware"]),
            "poll_hz": schema["telemetry"]["poll_hz"],
            "gap_ticks": schema["telemetry"]["gap_ticks"],
            "max_runs": schema["history"]["max_runs"],
            "max_samples": schema["history"]["max_samples"],
            "outcome": "Incomplete",
            "stop": None,
            "count": 0,
            "gaps": False,
        }
        self.previous = sample.tick
        self.model = (
            None
            if settings["mode"] in (4, 7, 8)
            or schema["hardware"]["kind"] == hardware.PENDULUM
            else RodModel(
                schema,
                self.current["poll_hz"],
                self.current["gap_ticks"],
                sample.tick,
                self.current["settings"],
            )
        )
        self._send()

    def stop(self, reason):
        if self.current and not self.current["stop"]:
            self.current["stop"] = {
                "reason": reason,
                "elapsed": time.monotonic() - self.origin,
            }
            self._send()

    def restart(self, sample, limit):
        """Keep gate-off evidence even if the operator never starts a drive."""
        try:
            self.pending.put_nowait((time.time(), sample, limit))
        except queue.Full:
            self.warning = "Cannot save gate-off restart."

    def capture(self, key, words):
        try:
            self.pending.put_nowait((key, words))
        except queue.Full:
            self.warning = "Cannot save run trace."

    def report(self, sample, target=None):
        run = self.current
        if not run:
            return
        if sample.run != run["run"]:
            # An idle report from before the command can still be in flight.
            if run["count"] or sample.state == "fault":
                self.finish("Incomplete")
            return
        if (sample.tick - self.previous) % 2**32 > run["gap_ticks"]:
            run["gaps"] = True
        self.previous = sample.tick
        run["count"] += 1
        if run["count"] > run["max_samples"]:
            run["gaps"] = True
        if sample.state == "fault":
            run["outcome"] = f"Fault · {sample.fault}"
        elif sample.state == "idle":
            if run["settings"]["mode"] in (7, 8):
                run["outcome"] = (run["stop"] or {}).get("reason") or "Time limit"
            else:
                run["outcome"] = (
                    "Idle" if sample.gate_off else "Idle · gate unconfirmed"
                )
        self._send(sample, target)
        if sample.state in ("idle", "fault"):
            self.current = None

    def finish(self, outcome="Disconnected"):
        if self.current:
            self.current["outcome"] = outcome
            self._send()
            self.current = None

    def _send(self, sample=None, target=None):
        try:
            self.pending.put_nowait(
                (
                    self.current.copy(),
                    time.monotonic() - self.origin,
                    sample,
                    target,
                    self.model,
                )
            )
        except queue.Full:
            self.current["gaps"] = True
            self.warning = "Run log queue full. Some data was lost."

    def close(self):
        # Only at server shutdown, after USB has been closed.
        try:
            self.pending.put(None, timeout=1)
            self.worker.join(timeout=2)
        except queue.Full:
            pass

    def _writer(self):
        db = None
        try:
            while (item := self.pending.get()) is not None:
                try:
                    if db is None:
                        self.path.parent.mkdir(exist_ok=True)
                        db = sqlite3.connect(self.path)
                        db.executescript("""
                            PRAGMA journal_mode=WAL;
                            PRAGMA synchronous=NORMAL;
                            PRAGMA foreign_keys=ON;
                            CREATE TABLE IF NOT EXISTS runs (id TEXT PRIMARY KEY, summary TEXT);
                            CREATE TABLE IF NOT EXISTS restarts (recorded REAL, report TEXT);
                            CREATE TABLE IF NOT EXISTS probes (
                                id TEXT PRIMARY KEY REFERENCES runs ON DELETE CASCADE, words TEXT
                            );
                            CREATE TABLE IF NOT EXISTS samples (
                                id TEXT REFERENCES runs ON DELETE CASCADE,
                                seq INTEGER, report TEXT, PRIMARY KEY(id, seq)
                            );
                        """)
                    if len(item) == 3:
                        recorded, sample, limit = item
                        with db:
                            db.execute(
                                "INSERT INTO restarts VALUES (?,?)",
                                (recorded, json.dumps(asdict(sample))),
                            )
                            db.execute(
                                "DELETE FROM restarts WHERE rowid IN (SELECT rowid FROM restarts ORDER BY rowid DESC LIMIT -1 OFFSET ?)",
                                (limit,),
                            )
                        continue
                    if len(item) == 2:
                        with db:
                            db.execute(
                                "INSERT INTO probes VALUES (?,?)",
                                (item[0], json.dumps(item[1])),
                            )
                        self.last_capture = item[0]
                        continue
                    run, elapsed, sample, target, model = item
                    with db:
                        self._store(db, run, elapsed, sample, target)
                    if model is not None and sample is not None:
                        # The log thread owns the fit buffers. A numerical
                        # failure must never interrupt recording or control.
                        try:
                            model.update(sample)
                        except (ArithmeticError, ValueError):
                            model.result = None
                            self.warning = "Mechanical fit unavailable."
                except (OSError, sqlite3.Error):
                    self.warning = "Cannot save run data. Check server storage."
                    if db:
                        db.close()
                        db = None
                finally:
                    self.pending.task_done()
        finally:
            if db:
                db.close()

    @staticmethod
    def _store(db, run, elapsed, sample, target):
        key = run["id"]
        db.execute(
            "INSERT INTO runs VALUES (?, ?) ON CONFLICT(id) DO UPDATE SET summary=excluded.summary",
            (key, json.dumps(run)),
        )
        if sample:
            db.execute(
                "INSERT INTO samples VALUES (?, ?, ?)",
                (
                    key,
                    run["count"],
                    json.dumps(
                        dict(
                            elapsed=elapsed,
                            **asdict(sample),
                            **{f"stream_{k}": v for k, v in (target or {}).items()},
                        )
                    ),
                ),
            )
            if run["count"] > run["max_samples"]:
                db.execute(
                    "DELETE FROM samples WHERE id=? AND seq<=?",
                    (key, run["count"] - run["max_samples"]),
                )
        if not sample or run["count"] == 1:
            db.execute(
                "DELETE FROM runs WHERE rowid IN (SELECT rowid FROM runs ORDER BY rowid DESC LIMIT -1 OFFSET ?)",
                (run["max_runs"],),
            )

    def assign(self, keys, setup):
        """Set the hardware of runs recorded without it, all of them for None."""
        changed = 0
        if not self.path.exists():
            return changed
        active = self.current
        with closing(sqlite3.connect(self.path)) as db, db:
            for key, raw in db.execute("SELECT id, summary FROM runs").fetchall():
                if active and active["id"] == key:
                    continue
                known = upgrade(json.loads(raw))["hardware"]
                if keys is None and known or keys is not None and key not in keys:
                    continue
                # A recorded setup is evidence. Only a manual choice can change.
                require(
                    not known or known.get("assigned"),
                    "This run recorded its hardware.",
                )
                run = json.loads(raw) | {"hardware": setup | {"assigned": True}}
                db.execute(
                    "UPDATE runs SET summary=? WHERE id=?", (json.dumps(run), key)
                )
                changed += 1
        return changed

    def motion_traces(self, keys=()):
        """Read only completed motion captures, without loading 50 Hz reports."""
        if not self.path.exists():
            return []
        with closing(sqlite3.connect(self.path)) as db:
            if not db.execute(
                "SELECT 1 FROM sqlite_master WHERE name='probes'"
            ).fetchone():
                return []
            query = """SELECT summary, json_array_length(words)
                       FROM runs JOIN probes USING(id) ORDER BY runs.rowid DESC"""
            result = []
            for raw, n in db.execute(query):
                run = upgrade(json.loads(raw))
                if run["version"] != RUST_LOG_VERSION or run["settings"]["mode"] in (
                    4,
                    7,
                    8,
                ):
                    continue
                key = run["id"]
                if keys and key not in keys:
                    continue
                item = {
                    "id": key,
                    "started": run["started"],
                    "count": n,
                    "gain": run["settings"]["b0"] / 100,
                }
                if keys:
                    item["words"] = json.loads(
                        db.execute(
                            "SELECT words FROM probes WHERE id=?", (key,)
                        ).fetchone()[0]
                    )
                result.append(item)
            return result

    def read(self, key=None):
        """Snapshot from a separate HTTP thread. No motor lock or session."""
        rows = []
        if self.path.exists():
            with closing(sqlite3.connect(self.path)) as db:
                db.execute("BEGIN")
                query = "SELECT summary FROM runs"
                if key is None:
                    records = db.execute(query + " ORDER BY rowid DESC")
                else:
                    records = db.execute(query + " WHERE id=?", (key,))
                for (raw,) in records:
                    run = upgrade(json.loads(raw))
                    if run["version"] != RUST_LOG_VERSION:
                        continue
                    # RUST1 recordings made before configurable polling.
                    run.setdefault("poll_hz", 50)
                    run.setdefault("gap_ticks", 600)
                    active = self.current
                    if active and active["id"] == run["id"]:
                        run["outcome"] = "Recording"
                    if key is not None:
                        if run["settings"]["mode"] in (4, 8):
                            trace = db.execute(
                                "SELECT words FROM probes WHERE id=?", (key,)
                            ).fetchone()
                            if trace:
                                run["trace"] = json.loads(trace[0])
                        run["samples"] = [
                            json.loads(s)
                            for (s,) in db.execute(
                                "SELECT report FROM samples WHERE id=? ORDER BY seq",
                                (key,),
                            )
                        ]
                        if len(run["samples"]) != run["count"]:
                            run["gaps"] = True
                    rows.append(run)
        return {"runs": rows, "warning": self.warning}
