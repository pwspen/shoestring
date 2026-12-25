"""Local swing winners. Keep earlier winners identifiable after a better search."""

import hashlib
import json
from dataclasses import asdict, dataclass

from robot import firmware_limits
from robot.control import balance_design, swing
from robot.dashboard import hardware


@dataclass(frozen=True)
class Plan:
    seed: int | None = None
    knots: tuple[float, ...] | None = None
    balance_ms: int | None = None  # absent on original fixed-duration boards

    @property
    def catch_ms(self):
        return swing.knot_time(self.knots)

    def duration(self, cfg):
        if self.balance_ms is None:
            return cfg["simulation"]["duration_ms"]
        return self.catch_ms + self.balance_ms


class Plans:
    def __init__(self, raw, rig):
        self.raw = raw
        self.values = rig["values"] if rig["values"] != rig["design"] else None
        # Keep the v2 storage key so saved knots are re-scored with the new observer.
        # Use all actual model inputs, including validation and exposure settings.
        model = json.dumps(
            [
                self.values,
                firmware_limits.load()["crc"],
                balance_design.identity(raw, self.values, legacy=True),
            ],
            sort_keys=True,
            allow_nan=False,
        )
        key = hashlib.sha256(raw + model.encode()).hexdigest()
        self.path = hardware.CONFIG.with_name(f"swing-{key}.json")
        self.next_seed = 1
        self.rescore = False
        self.winners = []
        if self.path.exists():
            saved = json.loads(self.path.read_bytes())
            # Retry the first batch once under the corrected search objective.
            # Keep earlier knots so deployed plans can still be identified.
            self.rescore = saved.get("search_version") != 4
            if saved.get("search_version") in (3, 4):
                self.next_seed = saved["next_seed"]
            self.winners = [
                Plan(
                    p["seed"],
                    tuple(p["knots"]) if p["knots"] is not None else None,
                    p.get("balance_ms"),
                )
                for p in saved["winners"]
            ]

    def design(self, plan):
        return balance_design.identity(
            self.raw, self.values, plan.knots, plan.balance_ms
        )

    @property
    def best(self):
        return self.winners[-1] if self.winners else Plan()

    def find(self, design, *, legacy=False):
        for plan in [Plan(), *self.winners]:
            if (
                balance_design.identity(
                    self.raw, self.values, plan.knots, plan.balance_ms, legacy=legacy
                )
                == design
            ):
                return plan
        return None

    def evaluate(self, plan, *, check_batch=None):
        return balance_design.plan(
            self.raw, self.values, plan.knots, plan.balance_ms, check_batch=check_batch
        )

    def seeds(self):
        # Seed 42 already supplies the original custom build.
        start = self.next_seed
        return [s if s < 42 else s + 1 for s in range(start, start + 4)]

    def check_batch(self, searching):
        # The saved cursor reproduces the latest independent check after restart.
        return self.next_seed + (len(self.seeds()) if searching else 0)

    def save(self, winner):
        if winner != self.best:
            self.winners.append(winner)
        self.next_seed = self.check_batch(True)
        hardware.write_settings(
            self.path,
            {
                "search_version": 4,
                "next_seed": self.next_seed,
                "winners": [asdict(p) for p in self.winners],
            },
        )
