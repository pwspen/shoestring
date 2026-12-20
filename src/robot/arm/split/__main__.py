"""Generate the dedicated split inspection bundle without invoking SolidCraft."""

from pathlib import Path

from robot.arm import spec
from robot.arm.split import report


def main():
    report.generate(spec.load(split=True), Path("build/split/arm.json"))


if __name__ == "__main__":
    main()
