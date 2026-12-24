"""Run with mise run vision."""

from pathlib import Path

from robot.arm import spec
from robot.arm.vision import bench, export
from robot.arm.vision.model import Study
from robot.arm.vision.report import report
from robot.arm.vision.sweep import installed, sweep


def main():
    study = Study(spec.load(split=True))
    folder = Path("build/vision")
    folder.mkdir(parents=True, exist_ok=True)
    poses, loom = installed(study, study.v.working, study.v.stations[study.v.station])
    bench.write(loom, folder)
    export.write(study, loom, folder)
    results = sweep(study, poses, loom)
    path = folder / "report.md"
    path.write_text("\n".join(report(study, poses, loom, results)) + "\n")
    print(path.read_text())


if __name__ == "__main__":
    main()
