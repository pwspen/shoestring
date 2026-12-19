"""One local subscriber, with a shared latest-value cache for dashboard tabs."""

import logging
import threading
from collections import deque
from contextlib import closing
from http.client import HTTPConnection, HTTPException
from uuid import uuid4

from robot.dashboard import rrd

logger = logging.getLogger(__name__)


class Live:
    """A tab presents the cursor of its last successful read. No per-tab queue."""

    def __init__(self) -> None:
        self.changed = threading.Condition()
        self.stopped = threading.Event()
        self.store = b""
        self.reset()

    def reset(self) -> None:
        self.epoch = uuid4().hex
        self.version = 0
        self.info = b""
        self.layout = b""
        self.layout_version = 0
        self.pending = bytearray()
        self.static: dict[str, tuple[int, rrd.Record]] = {}
        self.current: dict[str, tuple[int, bytes]] = {}
        self.charts: dict[str, deque[tuple[int, bytes]]] = {}
        self.events: deque[tuple[int, bytes]] = deque(maxlen=32)

    def put(self, record: rrd.Record) -> None:
        with self.changed:
            if record.blueprint:
                if record.kind == rrd.STORE:
                    self.pending.clear()
                self.pending.extend(record.wire)
                if record.kind != rrd.ACTIVATE:
                    return
                self.layout = bytes(self.pending)
                self.pending.clear()
                self.layout_version = self.version + 1
            elif record.kind == rrd.STORE:
                if record.store == self.store:
                    return
                self.reset()
                self.store = record.store
                self.info = record.wire
            elif record.store != self.store:
                return
            elif record.static is not None:
                previous = self.static.get(record.path)
                if previous and record.static.equals(previous[1].static):
                    return
                self.static[record.path] = self.version + 1, record
            else:
                item = self.version + 1, record.wire
                if record.chart:
                    # Batch up to 100 ms at 50 Hz, including short load peaks.
                    self.charts.setdefault(record.path, deque(maxlen=5)).append(item)
                elif record.path == "/events":
                    self.events.append(item)
                else:
                    self.current[record.path] = item
            self.version += 1
            self.changed.notify_all()

    def read(self, cursor: str, timeout: float = 1.0) -> tuple[str, bytes]:
        epoch, _, number = cursor.partition(".")
        since = int(number) if number.isdecimal() and len(number) < 20 else 0
        with self.changed:
            self.changed.wait_for(
                lambda: self.info and (epoch != self.epoch or self.version != since),
                timeout,
            )
            if not self.info:
                return "", b""
            parts = []
            if epoch != self.epoch or not 0 < since <= self.version:
                since = 0
                parts.append(self.info)
            if self.layout and self.layout_version > since:
                parts.append(self.layout)
            parts.extend(r.wire for v, r in self.static.values() if v > since)
            updates = list(self.current.values()) + list(self.events)
            for samples in self.charts.values():
                updates.extend(samples)
            parts.extend(data for v, data in sorted(updates) if v > since)
            next_cursor = f"{self.epoch}.{self.version}"
        return next_cursor, b"".join([rrd.HEADER, *parts]) if parts else b""

    def follow(self, host: str, port: int) -> None:
        """Drain the proxy even when nobody is watching, including startup."""
        while not self.stopped.is_set():
            try:
                with closing(HTTPConnection(host, port)) as connection:
                    for record in rrd.records(connection):
                        if self.stopped.is_set():
                            return
                        self.put(record)
            except (OSError, HTTPException, ValueError, KeyError, IndexError):
                logger.exception("Dashboard lost the local Rerun stream")
            self.stopped.wait(1)
