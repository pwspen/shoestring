"""Local swing winners. Keep earlier winners identifiable after a better search."""

import hashlib
import json
from dataclasses import dataclass

from robot import firmware_limits
from robot.control import balance_design
from robot.dashboard import hardware


@dataclass(frozen=True)
class Plan:
    seed: int | None = None
    knots: tuple[float, ...] | None = None


class Plans:
    def __init__(self, raw, rig):
        self.raw = raw
        self.values = rig["values"] if rig["values"] != rig["design"] else None
        # Use all actual model inputs, including validation and exposure settings.
        model = json.dumps(
            [self.values, firmware_limits.load()["crc"], self.design(Plan())],
            sort_keys=True,
            allow_nan=False,
        )
        key = hashlib.sha256(raw + model.encode()).hexdigest()
        self.path = hardware.CONFIG.with_name(f"swing-{key}.json")
        self.next_seed = 1
        self.winners = []
        if self.path.exists():
            saved = json.loads(self.path.read_bytes())
            # Retry the first batch once under the corrected search objective.
            # Keep earlier knots so deployed plans can still be identified.
            if saved.get("search_version") == 2:
                self.next_seed = saved["next_seed"]
            self.winners = [
                Plan(p["seed"], tuple(p["knots"])) for p in saved["winners"]
            ]

    def design(self, plan):
        return balance_design.identity(self.raw, self.values, plan.knots)

    @property
    def best(self):
        return self.winners[-1] if self.winners else Plan()

    def find(self, design):
        for plan in [Plan(), *self.winners]:
            if self.design(plan) == design:
                return plan
        return None

    def evaluate(self, plan):
        return balance_design.plan(self.raw, self.values, plan.knots)

    def seeds(self):
        # Seed 42 already supplies the original custom build.
        start = self.next_seed
        return [s if s < 42 else s + 1 for s in range(start, start + 4)]

    def save(self, winner):
        if winner != self.best:
            self.winners.append(winner)
        self.next_seed += len(self.seeds())
        hardware.write_settings(
            self.path,
            {
                "search_version": 2,
                "next_seed": self.next_seed,
                "winners": [{"seed": p.seed, "knots": p.knots} for p in self.winners],
            },
        )
