"""Pinned SO-100 and SO-101 URDFs and meshes, shared by the Newton models."""

import re
import urllib.request
from pathlib import Path

COMMIT = "141aea7bcac2744d92998e30268c413202a56f96"
SOURCE = (
    f"https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/{COMMIT}/Simulation"
)


def _fetch(url: str, path: Path) -> None:
    if path.exists():
        return
    print(f"Downloading {path.parent.name}/{path.name}")
    path.parent.mkdir(parents=True, exist_ok=True)
    with urllib.request.urlopen(url, timeout=30) as response:
        data = response.read()
    part = path.with_name(path.name + ".part")
    part.write_bytes(data)
    part.rename(path)


def fetch(model: str, name: str) -> Path:
    """Cache the visual model once, including each distinct STL it references."""
    cache = Path.home() / ".cache" / "robot" / f"{model.lower()}-{COMMIT[:7]}"
    source = f"{SOURCE}/{model}"
    urdf = cache / name
    _fetch(f"{source}/{name}", urdf)
    fixed = urdf.with_suffix(".newton.urdf")
    if not fixed.exists() or "<collision " in fixed.read_text():
        # Collisions repeat the visuals, and some SO-100 ones end in </visual>.
        text = re.sub(
            r"<collision\b[^>]*>.*?</(?:collision|visual)>",
            "",
            urdf.read_text(),
            flags=re.DOTALL,
        )
        fixed.write_text(text)
    for mesh in set(re.findall(r'filename="(assets/\w+\.stl)"', fixed.read_text())):
        _fetch(f"{source}/{mesh}", cache / mesh)
    return fixed
