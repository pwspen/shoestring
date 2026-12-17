"""Serve the robot site, rerun's web viewer, and
the controls of whichever run is up, relayed to its supervisor's API.

The page asks `/config.json` where the rerun stream is and where to import the
viewer from. `/events`, `/settings` and `/control` are passed through to the
run's API (`dashboard.py`); with no run, `/events` says so every second and
picks the run up when one starts, and the actions answer 503.
"""

import json
import shutil
import threading
import time
import urllib.error
import urllib.request
from collections.abc import Callable
from dataclasses import dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

import rerun

from robot.dashboard import DASHBOARD_PATH, web_viewer

HERE = Path(__file__).parent
SHELL = (
    b"<!doctype html><meta charset=utf-8><title>Follower dashboard</title>"
    b"<body><script type=module src=/dashboard.js></script>"
)
TYPES = {".js": "text/javascript; charset=utf-8", ".wasm": "application/wasm"}
ACTIONS = ("/settings", "/control")
NO_RUN = b'data: {"process": null}\n\n'
RETRY = 1.0  # s between looks for a run


@dataclass(frozen=True)
class Tool:
    title: str
    description: str
    illustration: str
    render: Callable[[], bytes]


def gravity() -> bytes:
    # Only load the arm model when someone opens the simulator.
    from robot.dashboard.gravity import render

    return render()


TOOLS = {
    DASHBOARD_PATH: Tool(
        "Live dashboard",
        "Watch the arm in 3D, inspect joint loads and control a live or simulated run.",
        "arm",
        lambda: SHELL,
    ),
    "/parts.html": Tool(
        "Mass and inertia",
        "Compare designs and see how much each part contributes to mass and joint inertia.",
        "bars",
        lambda: (HERE / "parts.html").read_bytes(),
    ),
    "/gravity": Tool(
        "Gravity balance",
        "Adjust joint angles to see how springs change the torque each motor needs.",
        "spring",
        gravity,
    ),
}


def home() -> bytes:
    links = "".join(
        f'''<a href="{path}">
          <svg aria-hidden="true" viewBox="0 0 240 152"><use href="#{tool.illustration}"/></svg>
          <div><h2>{tool.title}</h2><p>{tool.description}</p></div>
        </a>'''
        for path, tool in TOOLS.items()
    )
    return (HERE / "home.html").read_text().replace("<!--TOOLS-->", links).encode()


class ClientGone(Exception):
    """The browser closed the stream."""


class Page:
    def __init__(
        self,
        host: str,
        port: int,
        grpc_port: int,
        api: Callable[[], str | None],
        viewer: Callable[[], Path] = web_viewer.fetch,
    ) -> None:
        """`api` gives the run's API URL, or None while there's no run."""
        self.api = api
        self.viewer = viewer()
        self.config = json.dumps(
            {
                "grpc_port": grpc_port,
                "viewer": f"/web-viewer/{rerun.__version__}/index.js",
            }
        ).encode()
        self.server = ThreadingHTTPServer((host, port), self._handler())
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def close(self) -> None:
        self.server.shutdown()
        self.server.server_close()

    def _handler(self) -> type[BaseHTTPRequestHandler]:
        page = self
        viewer_prefix = f"/web-viewer/{rerun.__version__}/"

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self) -> None:
                if self.path == "/":
                    self._send(home(), "text/html; charset=utf-8")
                elif tool := TOOLS.get(self.path):
                    self._send(tool.render(), "text/html; charset=utf-8")
                elif self.path == "/dashboard.js":
                    self._send((HERE / "dashboard.js").read_bytes(), TYPES[".js"])
                elif self.path == "/config.json":
                    self._send(page.config, "application/json")
                elif self.path == "/events":
                    self._events()
                elif self.path.startswith(viewer_prefix):
                    self._viewer(self.path.removeprefix(viewer_prefix))
                else:
                    self.send_error(404)

            def do_POST(self) -> None:
                if self.path not in ACTIONS:
                    self.send_error(404)
                    return
                body = self.rfile.read(int(self.headers.get("Content-Length", 0)))
                api = page.api()
                if api is None:
                    error = {"error": "no run: start one with `uv run main`"}
                    self._send(json.dumps(error).encode(), "application/json", 503)
                    return
                request = urllib.request.Request(api + self.path[1:], body)
                try:
                    with urllib.request.urlopen(request, timeout=10) as reply:
                        code, data = reply.status, reply.read()
                except urllib.error.HTTPError as error:
                    code, data = error.code, error.read()
                except OSError as error:
                    code = 502
                    data = json.dumps({"error": f"run unreachable: {error}"}).encode()
                self._send(data, "application/json", code)

            def _viewer(self, name: str) -> None:
                if name not in web_viewer.FILES:
                    self.send_error(404)
                    return
                path = page.viewer / name
                self.send_response(200)
                self.send_header("Content-Type", TYPES[path.suffix])
                self.send_header("Content-Length", str(path.stat().st_size))
                # The path carries the version, so it never changes.
                self.send_header("Cache-Control", "max-age=31536000, immutable")
                self.end_headers()
                with path.open("rb") as file:
                    shutil.copyfileobj(file, self.wfile)

            def _send(self, body: bytes, content_type: str, code: int = 200) -> None:
                self.send_response(code)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def _write(self, data: bytes) -> None:
                try:
                    self.wfile.write(data)
                    self.wfile.flush()
                except OSError as error:
                    raise ClientGone from error

            def _events(self) -> None:
                """The run's stream, passed through, or NO_RUN between runs."""
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    while True:
                        api = page.api()
                        if api:
                            try:
                                # The run's stream sends at least every second.
                                with urllib.request.urlopen(
                                    api + "events", timeout=5
                                ) as upstream:
                                    for line in upstream:
                                        self._write(line)
                            except OSError:
                                pass  # the run stopped
                        self._write(NO_RUN)
                        time.sleep(RETRY)
                except ClientGone:
                    pass

            def log_message(self, format: str, *args: Any) -> None:
                pass

        return Handler
