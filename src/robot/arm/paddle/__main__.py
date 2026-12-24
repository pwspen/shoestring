"""Generate standalone inspection models and the geometric and drive screens."""

from dataclasses import replace
from pathlib import Path

from robot.arm import spec
from robot.arm.paddle import export
from robot.arm.paddle.model import Study
from robot.arm.paddle.report import report
from robot.arm.paddle.screen import Screen


def main():
    folder = Path("build/paddle")
    arm = spec.load(split=True)
    screen = Screen(Study(arm))
    comparison = replace(arm, paddle=replace(arm.paddle, advance=arm.paddle.compare))
    export.write(screen, folder)
    export.write(Screen(Study(comparison)), folder / "comparison")
    result = "\n".join(report(screen)) + "\n"
    (folder / "report.md").write_text(result)
    print(result)


if __name__ == "__main__":
    main()
