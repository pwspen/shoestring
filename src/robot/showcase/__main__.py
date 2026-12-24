"""Render a seamless, silent GitHub attachment from simulation time."""

import subprocess
from contextlib import closing
from pathlib import Path
from tempfile import TemporaryDirectory

from robot.robots.arm import ARM
from robot.showcase import MOVIE
from robot.showcase.capture import frames
from robot.showcase.motion import DURATION
from robot.showcase.scene import FPS

LIMIT = 9_500_000
BUFFER_KBIT = 4800
CONTAINER_KBIT = 700


def encode(path: Path):
    from imageio_ffmpeg import get_ffmpeg_exe

    # Cap peak bitrate plus one buffer below the attachment budget. Check
    # the finished file as well because the container adds overhead.
    video_kbit = LIMIT * 8 // 1000 - BUFFER_KBIT - CONTAINER_KBIT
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
        f"{video_kbit // DURATION}k",
        "-bufsize",
        f"{BUFFER_KBIT}k",
        "-movflags",
        "+faststart",
        str(path),
    ]
    with (
        subprocess.Popen(cmd, stdin=subprocess.PIPE) as encoder,
        closing(frames()) as images,
    ):
        assert encoder.stdin
        for i, image in enumerate(images):
            if i % FPS == 0:
                print(f"Rendering second {1 + i // FPS} of {DURATION}", flush=True)
            encoder.stdin.write(image.tobytes())
    if encoder.returncode:
        raise subprocess.CalledProcessError(encoder.returncode, cmd)
    if path.stat().st_size >= LIMIT:
        raise ValueError("Video exceeds the README attachment budget")


def main():
    if not ARM.split.enabled:
        raise SystemExit("The showcase requires the split arm. Unset ROBOT_SPLIT.")
    MOVIE.parent.mkdir(exist_ok=True)
    with TemporaryDirectory(dir=MOVIE.parent) as staging:
        movie = Path(staging) / MOVIE.name
        encode(movie)
        movie.replace(MOVIE)
    print(f"{MOVIE} ({MOVIE.stat().st_size:,} bytes)")


if __name__ == "__main__":
    main()
