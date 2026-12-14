"""rerun's web viewer for the dashboard page: the `@rerun-io/web-viewer` npm
package, which must be the same version as the Python SDK the runs log with.

It is downloaded once into `~/.cache/robot/`, checked against the npm
registry's checksum, and served by the page server; there's no JS build.
"""

import base64
import hashlib
import io
import tarfile
import urllib.request
from pathlib import Path

import rerun

# Bumping rerun-sdk means adding its package's `dist.integrity` here:
# `npm view @rerun-io/web-viewer@VERSION dist.integrity`.
INTEGRITY = {
    "0.44.0": "sha512-7qWL9qBsSLA1RYvIuY/jybAYRk0+iNeK5WGp2+SgUYFxNJHcBWDvaen+lAfaCS30fIEwypEv5ME9hOM807bOMg==",
}
# What the page imports; index.js bundles its one dependency.
FILES = ["index.js", "re_viewer.js", "re_viewer_bg.wasm"]
CACHE = Path.home() / ".cache" / "robot"


def tarball(version: str) -> str:
    return f"https://registry.npmjs.org/@rerun-io/web-viewer/-/web-viewer-{version}.tgz"


def verify(data: bytes, integrity: str) -> None:
    algorithm, _, expected = integrity.partition("-")
    digest = base64.b64encode(hashlib.new(algorithm, data).digest()).decode()
    if digest != expected:
        raise ValueError(f"web viewer download doesn't match its checksum {integrity}")


def unpack(data: bytes, folder: Path) -> None:
    """Write FILES from the npm tarball into `folder`, nothing else."""
    folder.mkdir(parents=True, exist_ok=True)
    with tarfile.open(fileobj=io.BytesIO(data), mode="r:gz") as archive:
        for name in FILES:
            member = archive.extractfile(f"package/{name}")
            if member is None:
                raise ValueError(f"web viewer package has no {name}")
            part = folder / f"{name}.part"
            part.write_bytes(member.read())
            part.rename(folder / name)


def fetch(version: str = rerun.__version__, cache: Path = CACHE) -> Path:
    """The folder holding the viewer for `version`, downloading it if missing."""
    folder = cache / f"web-viewer-{version}"
    if all((folder / name).exists() for name in FILES):
        return folder
    if version not in INTEGRITY:
        raise ValueError(
            f"No checksum for @rerun-io/web-viewer {version}, the rerun-sdk "
            "version; add it to INTEGRITY in dashboard/web_viewer.py"
        )
    print(f"Downloading rerun's web viewer {version}")
    with urllib.request.urlopen(tarball(version), timeout=120) as response:
        data = response.read()
    verify(data, INTEGRITY[version])
    unpack(data, folder)
    return folder
