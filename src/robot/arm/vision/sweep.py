"""Sample interference of the study additions only. The installed arm has its own checks."""

from itertools import combinations

from robot.arm.split import check
from robot.arm.vision.harness import Harness
from robot.arm.vision.model import samples


def installed(study, distance, station):
    cams = [*study.pair(distance), study.depth(station)]
    poses = list(dict.fromkeys(samples(study.arm)))
    return poses, Harness(study, cams, poses)


def additions(f, loom):
    cams = loom.cams
    hand = [
        (f"{side} {k}", m)
        for side, cam in zip(("top", "bottom"), cams[:2], strict=True)
        for k, m in cam.shapes()
    ]
    return (
        check.transform(hand, f["hand"]),
        check.transform(cams[2].shapes() + loom.support(), f["forearm"]),
        loom.geometry(f),
    )


def sweep(study, poses, loom):
    results = {}
    for pose in poses:
        f = study.frames(pose)
        hand, boom, usb = additions(f, loom)
        lines = study.routes(pose, f)
        wrist = study.placed(pose, f, ["forearm", "carrier"])
        fingers = study.placed(pose, f, study.hand)
        arm = study.placed(pose, f, ["bank", "elbow_hub", "upper_arm", "turret"])

        def record(label, first, second, pose=pose):
            gap, x, y = check.gap(first, second, 0.010)
            results.setdefault(label, []).append((gap, x, y, pose.label()))

        # Exclude seating contacts only. Check the rest of each mount against its own link.
        record(
            "Hand mount vs fingers",
            hand,
            [
                (k, m)
                for k, m in fingers
                if k != "palm" and not k.startswith(("mount0_", "mount1_"))
            ],
        )
        record(
            "Boom vs guide",
            boom,
            [
                (k, m)
                for k, m in wrist
                if not k.startswith(("wrist_guide_plate", "wrist_station0_"))
            ],
        )
        record("Hand mount vs guide", hand, wrist)
        record("Boom vs hand including cameras", boom, fingers + hand)
        record("Mounts vs moving lines", hand + boom, lines)
        record("Mounts vs proximal arm", hand + boom, arm)
        record("Harness vs arm", usb, fingers + wrist + arm)
        record("Harness vs moving lines", usb, lines)
        record(
            "Harness vs rails",
            usb,
            [
                (k, m)
                for k, m in hand + boom
                if k.endswith(("rail", "spine", "mast", "boom", "sleeve", "lock"))
                and k != "tie rail"
            ],
        )
        for first, second in combinations(loom.names, 2):
            record(
                "Between leads",
                [(k, m) for k, m in usb if k.startswith(first)],
                [(k, m) for k, m in usb if k.startswith(second)],
            )
    return results
