"""Render a seamless, silent GitHub attachment from simulation time."""

import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory

import warp as wp

from robot.robots.arm import ARM
from robot.showcase import MOVIE
from robot.showcase.motion import DURATION
from robot.showcase.scene import Scene
from robot.showcase.studio import frame

FPS = 30
LIMIT = 9_500_000


def encode(scene: Scene, path: Path):
    from imageio_ffmpeg import get_ffmpeg_exe

    # Cap peak bitrate plus one buffer below the attachment budget. Check
    # the finished file as well because the container adds overhead.
    cmd = [
        get_ffmpeg_exe(),
        "-loglevel",
        "error",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        "1920x1080",
        "-r",
        str(FPS),
        "-i",
        "-",
        "-an",
        "-c:v",
        "libx264",
        "-pix_fmt",
        "yuv420p",
        "-preset",
        "slow",
        "-crf",
        "16",
        "-maxrate",
        "5800k",
        "-bufsize",
        "4800k",
        "-movflags",
        "+faststart",
        str(path),
    ]
    with subprocess.Popen(cmd, stdin=subprocess.PIPE) as encoder:
        assert encoder.stdin
        for i in range(FPS * DURATION):
            if i % FPS == 0:
                print(f"Rendering second {1 + i // FPS} of {DURATION}", flush=True)
            encoder.stdin.write(frame(scene, i / FPS, shutter=0.22 / FPS).tobytes())
    if encoder.returncode:
        raise subprocess.CalledProcessError(encoder.returncode, cmd)
    if path.stat().st_size >= LIMIT:
        raise ValueError("Video exceeds the README attachment budget")


def main():
    if not ARM.split.enabled:
        raise SystemExit("The showcase requires the split arm. Unset ROBOT_SPLIT.")
    MOVIE.parent.mkdir(exist_ok=True)
    with (
        TemporaryDirectory(dir=MOVIE.parent) as staging,
        wp.ScopedDevice(wp.get_preferred_device()),
    ):
        movie = Path(staging) / MOVIE.name
        encode(Scene(), movie)
        movie.replace(MOVIE)
    print(f"{MOVIE} ({MOVIE.stat().st_size:,} bytes)")


if __name__ == "__main__":
    main()
