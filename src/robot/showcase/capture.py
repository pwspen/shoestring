"""Capture just the 3D view in a private headless Rerun process."""

import math
import os
import socket
import subprocess
import time
from contextlib import contextmanager
from io import BytesIO
from pathlib import Path

import newton
import numpy as np
import rerun_cli
from PIL import Image
from rerun.experimental import ViewerClient

from robot.showcase.scene import FPS, FRAMES, VIEW, camera, record


@contextmanager
def headless():
    # The viewer client's spawn helper fixes the window at 1920x1080
    # including UI. Leave enough pixels for the tightest 1080p crop.
    binary = Path(rerun_cli.__file__).with_name("rerun")
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    url = f"rerun+http://127.0.0.1:{port}/proxy"
    with subprocess.Popen(
        [
            os.getenv("RERUN_CLI_PATH", str(binary)),
            "--headless",
            "--window-size",
            "3015x1764",
            "--bind",
            "127.0.0.1",
            "--port",
            str(port),
        ],
        # Keep viewer startup notifications out of screenshots.
        env={**os.environ, "RUST_LOG": "error"},
    ) as process:
        try:
            deadline = time.monotonic() + 15
            while process.poll() is None and time.monotonic() < deadline:
                try:
                    client = ViewerClient.connect(url)
                    break
                except ConnectionError:
                    time.sleep(0.1)
            else:
                raise RuntimeError(
                    "Headless Rerun failed to start. Check the Vulkan driver."
                )
            yield client
        finally:
            process.terminate()


def ready_view(client: ViewerClient):
    deadline = time.monotonic() + 30
    while time.monotonic() < deadline:
        state = client.get_state()
        complete = any(
            timeline.name == "frame" and timeline.end == FRAMES - 1
            for recording in state.recordings
            for timeline in recording.timelines
        )
        if complete:
            for view in state.views:
                if view.name == VIEW:
                    return view.view_id
        time.sleep(0.1)
    raise TimeoutError("Rerun did not receive the complete showcase")


def crop(size: tuple[int, int], t: float):
    # Rerun uses a 55-degree vertical field of view. Match the moving lens
    # with a centered crop, preserving the original aspect ratio.
    width, height = size
    _, front, _, _ = camera(t)
    h = height / (math.tan(math.radians(27.5)) * np.linalg.norm(front))
    w = h * 16 / 9
    if w > width or h > height:
        raise ValueError("Rerun view is too small for the requested field of view")
    return (width - w) / 2, (height - h) / 2, (width + w) / 2, (height + h) / 2


def frames(client: ViewerClient):
    viewer = newton.viewer.ViewerRerun(
        address=client.url, app_id="showcase", serve_web_viewer=False
    )
    try:
        record(viewer)
        view = ready_view(client)
        client.set_time("frame", sequence=0, play_state="paused")
        client.take_screenshot(view)  # Warm up the view and mesh uploads.
        for i in range(FRAMES):
            client.set_time("frame", sequence=i, play_state="paused")
            with Image.open(BytesIO(client.take_screenshot(view))) as image:
                yield image.convert("RGB").resize(
                    (1920, 1080),
                    Image.Resampling.LANCZOS,
                    box=crop(image.size, i / FPS),
                )
    finally:
        viewer.close()
