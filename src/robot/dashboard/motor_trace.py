"""Decode bounded post-shutdown diagnostics without renewing a motor session."""

import struct
import zlib

from robot.xdrive import require

ROW = struct.Struct("<5h4Hh4B")
HEADER = (
    "run",
    "last_tick",
    "count",
    "source",
    "qe",
    "de",
    "vq_limit",
    "vd_limit",
    "current_limit",
    "b_zero",
    "c_zero",
    "mode",
    "ramp",
)
TRIPS = {"TRACK_Q", "TRACK_D", "TRACK_DQ", "DECAY"}


class TraceReader:
    """One ordered, checksummed transfer. Never concatenate across runs."""

    def __init__(self):
        self.header = None
        self.payload = bytearray()

    def feed(self, line, sample):
        if (
            not sample
            or sample.version != 4
            or not sample.gate_off
            or (sample.state != "idle" and sample.fault not in TRIPS)
        ):
            self.header = None
            return None
        try:
            return self._read(line, sample)
        except ValueError:
            # A diagnostic failure must neither drive nor disconnect the controller.
            self.header = None
            return {"run": sample.run, "error": "Invalid or incomplete capture"}

    def _read(self, line, sample):
        tag, op, *fields = line.split()
        require(tag == b"TRACE4", "Wrong trace format")
        if op == b"B":
            h = dict(zip(HEADER, map(int, fields), strict=True))
            require(
                h["run"] == sample.run
                and 0 <= h["last_tick"] < 2**32
                and 1 <= h["count"] <= 1024
                and h["source"] in (0, 1, 2)
                and 1 <= h["qe"] <= 250
                and 1 <= h["de"] <= 250
                and 100 <= h["vq_limit"] <= 5560
                and 100 <= h["vd_limit"] <= 5560
                and 50 <= h["current_limit"] <= 7000
                and 1967000 <= h["b_zero"] <= 2031000
                and 1929000 <= h["c_zero"] <= 1993000
                and h["mode"] in (0, 1, 2)
                and 100 <= h["ramp"] <= 60000,
                "Invalid trace header",
            )
            self.header = h
            self.payload.clear()
            self.checksum = zlib.crc32(line)
            return None
        h = self.header
        if h is None:
            return None
        require(h["run"] == sample.run, "Run changed during trace")
        first, second = fields
        if op == b"D":
            offset = int(first)
            size = min(2, h["count"] - offset) * ROW.size
            require(
                offset * ROW.size == len(self.payload)
                and size > 0
                and len(second) == size * 2,
                "Unexpected trace packet",
            )
            self.payload.extend(bytes.fromhex(second.decode("ascii")))
            return None
        require(
            op == b"E"
            and int(first) == h["run"]
            and len(self.payload) == h["count"] * ROW.size
            and zlib.crc32(self.payload, self.checksum) == int(second),
            "Trace checksum or length mismatch",
        )
        self.header = None
        rows = list(ROW.iter_unpack(self.payload))
        stopping = 0
        for row in rows:
            tracking, quiet, flags, warnings = row[-4:]
            if flags & 1:
                stopping += 1
            require(
                tracking <= 200
                and quiet <= 40
                and flags < 32
                and warnings < 128
                and (not stopping or flags & 1),
                "Invalid cycle status",
            )
        require(
            bool(stopping) == bool(h["source"]) and stopping <= 600,
            "Inconsistent stop transition",
        )
        require(
            rows[-1][:5]
            == (sample.target, sample.q, sample.d, sample.vq_mv, sample.vd_mv)
            and (
                (sample.fault == "DECAY" and stopping == 600 and rows[-1][-3] < 40)
                or (sample.fault == "OK" and rows[-1][-3] == 40)
                or (sample.fault.startswith("TRACK_") and rows[-1][-4] == 200)
            ),
            "Trace does not match retained result",
        )
        return {**h, "fault": sample.fault, "rows": rows}
