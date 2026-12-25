"""Bounded history of dashboard RUN commands, separate from the USB loop."""

import json
import logging
import queue
import sqlite3
import threading
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing
from dataclasses import asdict
from pathlib import Path
from uuid import uuid4

from robot.dashboard import hardware, learning, motor_schema, recording

RUST_LOG_VERSION = 8
DATABASE = Path("motor-control/runs.sqlite3")


class RunLog:
    """One producer under the motor lock. Never wait for storage or a free slot."""

    def __init__(self, path):
        self.path = path
        self.pending = queue.Queue(maxsize=512)
        self.current = None
        self.warning = ""
        self.lesson = None
        # Filtered motions belong to the single fit worker.
        self.recent = deque(maxlen=3)
        self.fitter = ThreadPoolExecutor(max_workers=1, thread_name_prefix="motor-fit")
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
            "record": recording.layout().descr,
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
        self._send()
        return self.current["id"]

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

    def record(self, key, block):
        """Keep 1 kHz records of a run, also those that arrive after its end."""
        try:
            self.pending.put_nowait((key, block))
        except queue.Full:
            self.warning = "Run log queue full. Some data was lost."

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
            run["outcome"] = "Idle" if sample.gate_off else "Idle · gate unconfirmed"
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
        db = ended = None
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
                            CREATE TABLE IF NOT EXISTS records (
                                id TEXT REFERENCES runs ON DELETE CASCADE, block BLOB
                            );
                            CREATE INDEX IF NOT EXISTS records_id ON records(id);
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
                        key, block = item
                        if block:
                            with db:
                                db.execute("INSERT INTO records VALUES (?,?)", item)
                        # LOG follows READ and drains the ring, even if the
                        # final READ already saw gates off. Wait for both.
                        if key == ended:
                            self.fitter.submit(self._learn, key)
                            ended = None
                        continue
                    run, elapsed, sample, target = item
                    with db:
                        self._store(db, run, elapsed, sample, target)
                    if sample and sample.state in ("idle", "fault"):
                        ended = run["id"]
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
            self.fitter.shutdown()

    def _learn(self, key):
        """No USB or writer lock. A failed fit cannot interrupt logging."""
        try:
            runs = self.read(key, with_records=True)["runs"]
            if not runs:
                return
            run = runs[0]
            result = learning.learn(
                run, motor_schema.load(), run.pop("stream", None), self.recent
            )
        except ValueError as exc:
            result = {"reason": str(exc)}
        except Exception:
            logging.getLogger(__name__).exception(
                "Automatic motor fit failed for %s", key
            )
            result = {"reason": "Automatic fit failed. Check the server log."}
        self.lesson = result | {"id": key}
        try:
            with closing(sqlite3.connect(self.path)) as db, db:
                db.execute(
                    "UPDATE runs SET summary=json_set(summary, '$.lesson', json(?)) WHERE id=?",
                    (json.dumps(self.lesson, allow_nan=False), key),
                )
        except (sqlite3.Error, ValueError):
            self.warning = "Cannot save fit result in history."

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
                # Each report comes with one block of records.
                db.execute(
                    "DELETE FROM records WHERE rowid IN (SELECT rowid FROM records WHERE id=? ORDER BY rowid DESC LIMIT -1 OFFSET ?)",
                    (key, run["max_samples"]),
                )
        if not sample or run["count"] == 1:
            db.execute(
                "DELETE FROM runs WHERE rowid IN (SELECT rowid FROM runs ORDER BY rowid DESC LIMIT -1 OFFSET ?)",
                (run["max_runs"],),
            )

    def records(self, key):
        """A run's 1 kHz records, or None for one from before they were kept."""
        if not self.path.exists():
            return None
        with closing(sqlite3.connect(self.path)) as db:
            return self._records(db, key)

    @staticmethod
    def _records(db, key):
        row = db.execute("SELECT summary FROM runs WHERE id=?", (key,)).fetchone()
        fields = row and json.loads(row[0]).get("record")
        if not fields:
            return None
        blocks = db.execute(
            "SELECT block FROM records WHERE id=? ORDER BY rowid", (key,)
        )
        return recording.decode([block for (block,) in blocks], fields)

    def read(self, key=None, *, with_records=False):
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
                    run = json.loads(raw)
                    if run["version"] != RUST_LOG_VERSION:
                        continue
                    active = self.current
                    if active and active["id"] == run["id"]:
                        run["outcome"] = "Recording"
                    if key is not None:
                        run["samples"] = [
                            json.loads(s)
                            for (s,) in db.execute(
                                "SELECT report FROM samples WHERE id=? ORDER BY seq",
                                (key,),
                            )
                        ]
                        if len(run["samples"]) != run["count"]:
                            run["gaps"] = True
                        records = self._records(db, key)
                        if records is not None and len(records):
                            run["records"] = len(records)
                            run["lost"] = recording.lost(records)
                            if with_records:
                                run["stream"] = records
                    rows.append(run)
        return {"runs": rows, "warning": self.warning}
