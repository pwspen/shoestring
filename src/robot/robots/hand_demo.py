"""Five-second finger and wrist choreography in the simulated arm's command space."""

import math

FINGERS = ("thumb", "pair", "splay")
WRIST = ("wrist_flex", "wrist_deviation")
JOINTS = FINGERS + WRIST
PERIOD = 5.0
CLENCH_END = 0.75


def ease(fraction: float) -> float:
    return (1 - math.cos(math.pi * fraction)) / 2


class HandDemo:
    def __init__(
        self,
        now: float,
        command: dict[str, float],
        ranges: dict[str, tuple[float, float]],
    ):
        self.start = now
        self.fingers = tuple(n for n in FINGERS if n in ranges)
        self.initial = tuple(command[name + ".pos"] for name in self.fingers)
        self.wrist = [
            (name + ".pos", command[name + ".pos"], ranges[name][1]) for name in WRIST
        ]
        thumb_closed, thumb_open = ranges["thumb"]
        pair_closed, pair_open = ranges["pair"]
        if "splay" not in ranges:
            wide = (thumb_open, pair_open)
            pinch = (thumb_closed, pair_closed)
            self.frames = [
                (CLENCH_END, pinch, "Pinch"),
                (1.05, pinch, "Pinch"),
                (1.75, wide, "Open"),
                (2.6, wide, "Open"),
                (3.2, (thumb_closed, pair_open), "Thumb"),
                (3.8, wide, "Thumb"),
                (4.4, (thumb_open, pair_closed), "Finger pair"),
                (PERIOD, wide, "Finger pair"),
            ]
            return
        together, spread = ranges["splay"]
        wide = (thumb_open, pair_open, spread)
        fist = (thumb_closed, pair_closed, spread)
        # Spread before curling inward. Open fully before drawing the pair together.
        self.frames = [
            (0.35, (0, 0, spread), "Clench"),
            (CLENCH_END, fist, "Clench"),
            (1.05, fist, "Fist"),
            (1.75, wide, "Unclench"),
            (2.05, (thumb_open, pair_open, together), "Fingers together"),
            (2.6, wide, "Splay"),
            (2.9, (0, pair_open, spread), "Thumb"),
            (3.2, wide, "Thumb"),
            (3.5, (0, pair_open, spread), "Thumb"),
            (3.8, wide, "Thumb"),
            (4.1, (thumb_open, 0, spread), "Finger pair"),
            (4.4, wide, "Finger pair"),
            (4.7, (thumb_open, 0, spread), "Finger pair"),
            (PERIOD, wide, "Finger pair"),
        ]

    def apply(self, target: dict[str, float], now: float) -> str:
        """Ease between poses, entering the first cycle from the current hand."""
        elapsed = now - self.start
        phase = elapsed % PERIOD
        # Join the oval during the first clench. The arm's normal trim pass
        # scales both angles together where diagonal travel is shorter.
        angle = math.tau * phase / PERIOD
        blend = ease(min(1.0, elapsed / CLENCH_END))
        for (key, initial, limit), factor in zip(
            self.wrist, (math.sin(angle), math.cos(angle)), strict=True
        ):
            target[key] = initial + (limit * factor - initial) * blend

        start = 0.0
        pose = self.initial if elapsed < PERIOD else self.frames[-1][1]
        for end, next_pose, label in self.frames:
            if phase <= end:
                fraction = (phase - start) / (end - start)
                weight = ease(fraction)
                for name, a, b in zip(self.fingers, pose, next_pose, strict=True):
                    target[name + ".pos"] = a + (b - a) * weight
                return label
            start, pose = end, next_pose
        raise AssertionError("Hand demo does not cover its period")
