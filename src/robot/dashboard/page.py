"""Serve the robot site, rerun's web viewer, and
the controls of whichever run is up, relayed to its supervisor's API.

The page asks `/config.json` where to import the viewer from. `/live` supplies
the latest Rerun updates. `/events`, `/settings` and `/control` are passed through to the
run's API (`dashboard.py`); with no run, `/events` says so every second and
picks the run up when one starts, and the actions answer 503.

`/depth` shows the A010 depth camera plugged into this machine: `/depth/ports`
lists the serial ports it may be on, `/depth/events?port=…&unit=…` streams its
frames while the page is open and `/depth/settings` changes the depth unit.
"""

import gzip
import io
import json
import re
import shutil
import sqlite3
import threading
import time
import urllib.error
import urllib.request
from collections.abc import Callable
from dataclasses import dataclass
from html import escape
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import parse_qs, urlsplit

import rerun

from robot.dashboard import (
    DASHBOARD_PATH,
    bom,
    controller,
    fitting,
    force,
    friction,
    learning_settings,
    mechanism,
    motor,
    motor_fit,
    motor_formula,
    motor_model,
    motor_runs,
    motor_schema,
    motor_settings,
    observer,
    pendulum_evidence,
    swing,
    web_viewer,
)
from robot.dashboard.live import Live
from robot.depth import a010
from robot.showcase import MOVIE
from robot.xdrive import require

HERE = Path(__file__).parent
FINGER_KIT = Path("build/finger-v0")
SHELL = (
    b"<!doctype html><meta charset=utf-8><title>Follower dashboard</title>"
    b"<body><script type=module src=/dashboard.js></script>"
)
DEPTH_SHELL = (
    b"<!doctype html><meta charset=utf-8><title>Depth camera</title>"
    b'<meta name=viewport content="width=device-width, initial-scale=1">'
    b"<body><script type=module src=/depth.js></script>"
)
TYPES = {".js": "text/javascript; charset=utf-8", ".wasm": "application/wasm"}
ACTIONS = ("/settings", "/control", "/axes")
NO_RUN = b'data: {"process": null}\n\n'
RETRY = 1.0  # s between looks for a run
HEARTBEAT = 1.0  # s between depth status messages without a frame


@dataclass(frozen=True)
class Tool:
    title: str
    description: str
    illustration: str
    render: Callable[[], bytes]


def motor_page(name: str) -> bytes:
    html = (
        (HERE / name)
        .read_bytes()
        .replace(b"<!-- plots -->", (HERE / "motor-chart.html").read_bytes())
        .replace(b"<!-- mechanism -->", (HERE / "mechanism.html").read_bytes())
    )

    try:
        return motor_schema.render(
            html.decode(), history=name == "motor-history.html"
        ).encode()
    except (OSError, ValueError) as exc:
        return f"<h1>Check motor-control/motor.toml</h1><pre>{escape(str(exc))}</pre>".encode()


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
    "/bom": Tool(
        "Bill of materials",
        "Every sheet part to cut and every part to buy, with the fastener kit counts.",
        "list",
        bom.render,
    ),
    "/depth": Tool(
        "Depth camera",
        "Watch the MaixSense A010's live depth map and read distances off it.",
        "depth",
        lambda: DEPTH_SHELL,
    ),
    "/motor": Tool(
        "Motor control",
        "Run supervised current, velocity and position tests on the Rust XDrive.",
        "angle",
        lambda: motor_page("motor.html"),
    ),
    "/motor/fitting": Tool(
        "Fit motion",
        "Locate down and compare load models on recorded runs.",
        "angle",
        lambda: (HERE / "motor-fitting.html").read_bytes(),
    ),
    "/motor/force": Tool(
        "Force bench",
        "Jog the STS3215, calibrate the load cell and plot position and force.",
        "angle",
        lambda: (HERE / "force.html").read_bytes(),
    ),
    "/motor/swing": Tool(
        "Swing-up planner",
        "Plan and replay a double pendulum swing from hanging to upright.",
        "pendulum",
        lambda: (HERE / "swing.html").read_bytes(),
    ),
    "/motor/pendulum": Tool(
        "Double pendulum",
        "Explore how pivot placement, sensor noise and ballast affect balance.",
        "pendulum",
        lambda: (HERE / "pendulum.html").read_bytes(),
    ),
    "/motor/observer": Tool(
        "Observer Lab",
        "Compare state estimators on simulated or recorded 1 kHz motion.",
        "angle",
        lambda: (HERE / "observer.html").read_bytes(),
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
        depth: a010.Feed | None = None,
        live: Live | None = None,
    ) -> None:
        """`api` gives the run's API URL, or None while there's no run.
        `depth` is the camera feed, opened while someone watches `/depth`."""
        self.live = live
        self.api = api
        self.runs = motor_runs.RunLog(motor_runs.DATABASE)
        self.force = force.Bench()
        self.motor = motor.Motor(self.runs)
        self.controller = controller.Controller(self.motor)
        self.swing = swing.Planner()
        self.fit_lock = threading.Lock()
        self.depth = depth or a010.Feed()
        self.viewer = viewer()
        self.compressed = {
            name: gzip.compress((self.viewer / name).read_bytes(), compresslevel=6)
            for name in web_viewer.FILES
        }
        self.config = json.dumps(
            {
                "grpc_port": grpc_port,
                "viewer": f"/web-viewer/{rerun.__version__}/index.js",
            }
        ).encode()
        self.server = ThreadingHTTPServer((host, port), self._handler())
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def assign(self, data: dict) -> int:
        """Attach a saved configuration to runs that recorded none."""
        keys = data.get("runs")
        require(
            keys is None
            or (isinstance(keys, list) and all(isinstance(k, str) for k in keys)),
            "Select recorded runs.",
        )
        return self.runs.assign(keys, motor_schema.saved_hardware(data.get("hardware")))

    def close(self) -> None:
        self.server.shutdown()
        self.server.server_close()
        self.force.close()
        self.motor.close()
        self.runs.close()
        self.depth.stop()

    def _handler(self) -> type[BaseHTTPRequestHandler]:
        page = self
        viewer_prefix = f"/web-viewer/{rerun.__version__}/"

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self) -> None:
                url = urlsplit(self.path)
                if url.path == "/":
                    self._send(home(), "text/html; charset=utf-8")
                elif url.path == "/showcase.mp4":
                    self._movie(download=url.query == "download")
                elif url.path in ("/finger-v0.zip", "/finger-v0.svg"):
                    archive = url.path.endswith(".zip")
                    artifact = FINGER_KIT / (
                        "finger-v0.zip" if archive else "section.svg"
                    )
                    if artifact.is_file():
                        self._send(
                            artifact.read_bytes(),
                            "application/zip" if archive else "image/svg+xml",
                        )
                    else:
                        self.send_error(
                            404, "Generate the print kit with mise run finger-v0"
                        )
                elif tool := TOOLS.get(url.path):
                    self._send(tool.render(), "text/html; charset=utf-8")
                elif url.path in (
                    "/dashboard.js",
                    "/depth.js",
                    "/motor.js",
                    "/force.js",
                    "/motor-experiment.js",
                    "/pendulum.js",
                    "/swing.js",
                    "/mechanism-view.js",
                    "/motor-disturbance.js",
                    "/motor-scale.js",
                    "/motor-spectrum.js",
                    "/motor-spectrum-plot.js",
                    "/motor-ticker.js",
                    "/observer.js",
                    "/motor-learning.js",
                    "/motor-formula.js",
                    "/motor-pendulum.js",
                    "/motor-hardware.js",
                    "/motor-settings.js",
                    "/motor-form.js",
                    "/motor-chart.js",
                    "/motor-history.js",
                    "/motor-fitting.js",
                    "/motor-friction.js",
                ):
                    self._send((HERE / url.path[1:]).read_bytes(), TYPES[".js"])
                elif url.path == "/motor/pendulum/pendulum.zip":
                    from robot.arm.pendulum import kit

                    self._send(kit(), "application/zip")
                elif url.path == "/pendulum.json":
                    self._send(
                        (HERE / "pendulum.json").read_bytes(), "application/json"
                    )
                elif url.path == "/uPlot.min.css":
                    self._send((HERE / "uPlot.min.css").read_bytes(), "text/css")
                elif url.path == "/uPlot.iife.min.js":
                    body = (HERE / "uPlot.iife.min.js.gz").read_bytes()
                    if self._gzip():
                        self._send(body, TYPES[".js"], compressed=True)
                    else:
                        self._send(gzip.decompress(body), TYPES[".js"])
                elif url.path == "/motor-chart.css":
                    self._send((HERE / "motor-chart.css").read_bytes(), "text/css")
                elif url.path in (
                    "/motor/observer/traces",
                    "/motor/observer/benchmark",
                ):
                    try:
                        if url.path.endswith("/traces"):
                            self._json(page.runs.motion_traces())
                        else:
                            self._json(
                                observer.benchmark(
                                    page.runs,
                                    parse_qs(url.query, keep_blank_values=True),
                                )
                            )
                    except ValueError as exc:
                        self._json({"error": str(exc)}, 400)
                    except (OSError, sqlite3.Error):
                        self._json({"error": "Cannot read motion recordings."}, 500)
                elif url.path == "/motor/history":
                    self._send(
                        motor_page("motor-history.html"), "text/html; charset=utf-8"
                    )
                elif url.path == "/motor/fitting/config":
                    try:
                        key = parse_qs(url.query).get("run", [None])[0]
                        found = page.runs.read(key)["runs"] if key else [None]
                        if not found:
                            raise ValueError("Recording no longer available.")
                        self._json(fitting.options(motor_schema.load(), found[0]))
                    except (OSError, ValueError, sqlite3.Error) as exc:
                        self._json({"error": str(exc)}, 400)
                elif url.path == "/motor/swing/plan":
                    self._json(page.swing.latest)
                elif url.path == "/motor/controller":
                    self._json(page.controller.state)
                elif url.path == "/motor/evidence":
                    try:
                        replay = parse_qs(url.query).get("replay", [None])[0]
                        self._json(pendulum_evidence.snapshot(page.runs, replay))
                    except (ValueError, ArithmeticError) as exc:
                        self._json({"error": str(exc)}, 400)
                    except (OSError, sqlite3.Error):
                        self._json({"error": "Cannot read calibration history."}, 500)
                elif url.path == "/motor/friction":
                    try:
                        keys = parse_qs(url.query).get("id", [])
                        self._json(
                            friction.analyze(page.runs, keys, motor_schema.load())
                        )
                    except (ValueError, ArithmeticError) as exc:
                        self._json({"error": str(exc)}, 400)
                    except (OSError, sqlite3.Error):
                        self._json({"error": "Cannot read motion recordings."}, 500)
                elif url.path == "/motor/fit":
                    try:
                        self._json(
                            motor_fit.analyze(
                                page.runs,
                                parse_qs(url.query).get("id", []),
                                vertical="gravity" in parse_qs(url.query),
                            )
                        )
                    except ValueError as exc:
                        self._json({"error": str(exc)}, 400)
                    except (OSError, sqlite3.Error):
                        self._json({"error": "Cannot read run logs"}, 500)
                elif url.path == "/motor/runs":
                    key = parse_qs(url.query).get("id", [None])[0]
                    try:
                        # Incremental encoding lets the USB thread run even
                        # when reviewing tens of thousands of samples.
                        body = io.StringIO()
                        history = page.runs.read(key)
                        if key:
                            for run in history["runs"]:
                                mechanism.replay(run)
                                run["rod"] = motor_model.replay(
                                    run, motor_schema.load()
                                )
                        json.dump(history, body)
                    except (ValueError, OSError, sqlite3.Error):
                        self._json({"error": "Cannot read run logs"}, 500)
                    else:
                        self._send(body.getvalue().encode(), "application/json")
                elif url.path == "/motor/settings":
                    try:
                        self._json(motor_settings.load())
                    except (ValueError, OSError):
                        self._json({"error": "Cannot read motor settings"}, 500)
                elif url.path == "/config.json":
                    self._send(page.config, "application/json")
                elif url.path == "/live" and page.live:
                    cursor = parse_qs(url.query).get("after", [""])[0]
                    next_cursor, data = page.live.read(cursor)
                    encoded = len(data) > 1024 and self._gzip()
                    if encoded:
                        data = gzip.compress(data, compresslevel=1)
                    self.send_response(200)
                    self.send_header("X-Cursor", next_cursor)
                    self.send_header("Content-Type", "application/octet-stream")
                    self.send_header("Cache-Control", "no-store")
                    if encoded:
                        self.send_header("Content-Encoding", "gzip")
                    self.send_header("Content-Length", str(len(data)))
                    self.end_headers()
                    try:
                        self._write(data)
                    except ClientGone:
                        pass
                elif url.path == "/events":
                    self._events()
                elif url.path == "/depth/ports":
                    self._json(a010.candidates())
                elif url.path == "/depth/events":
                    self._depth(parse_qs(url.query))
                elif url.path.startswith(viewer_prefix):
                    self._viewer(url.path.removeprefix(viewer_prefix))
                else:
                    self.send_error(404)

            def do_POST(self) -> None:
                if self.path in (
                    "/motor/fitting",
                    "/motor/learning",
                    "/motor/formula",
                    "/motor/hardware",
                    "/motor/runs",
                    "/motor/controller",
                    "/motor/swing/plan",
                    "/motor/session",
                    "/motor/settings",
                    "/motor/force/session",
                ):
                    self._motor()
                    return
                if self.path == "/depth/settings":
                    self._depth_settings()
                    return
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

            def _motor(self) -> None:
                origin = self.headers.get("Origin")
                host = self.headers.get("Host")
                # A site proxy may rewrite Host. Browsers report the original
                # relationship in Sec-Fetch-Site even behind that proxy.
                site = self.headers.get("Sec-Fetch-Site")
                same_origin = (
                    site == "same-origin"
                    if site is not None
                    else host and origin in (f"http://{host}", f"https://{host}")
                )
                if (
                    not same_origin
                    or not origin
                    or origin == "null"
                    or self.headers.get_content_type() != "application/json"
                ):
                    self._json({"error": "Use the motor page on this site."}, 403)
                    return
                try:
                    size = int(self.headers.get("Content-Length", "0"))
                    limit = (
                        4096
                        if self.path
                        in (
                            "/motor/hardware",
                            "/motor/runs",
                            "/motor/formula",
                            "/motor/session",
                        )
                        else 1024
                    )
                    if self.path in ("/motor/fitting", "/motor/settings"):
                        limit = 16384
                    if not 0 < size <= limit:
                        raise ValueError("Invalid request size")
                    data = json.loads(self.rfile.read(size))
                    if self.path == "/motor/fitting":
                        if not page.fit_lock.acquire(blocking=False):
                            raise ValueError("A fit is already running.")
                        try:
                            result = fitting.analyze(
                                page.runs, motor_schema.load(), data
                            )
                            self._send(
                                json.dumps(result, allow_nan=False).encode(),
                                "application/json",
                            )
                        except (ArithmeticError, sqlite3.Error) as exc:
                            raise ValueError(
                                "Check recordings and parameter bounds."
                            ) from exc
                        finally:
                            page.fit_lock.release()
                        return
                    if self.path == "/motor/hardware":
                        self._json(page.controller.edit(data))
                        return
                    if self.path == "/motor/swing/plan":
                        self._json(page.swing.run(data))
                        return
                    if self.path == "/motor/controller":
                        self._json(page.controller.request(data))
                        return
                    if self.path == "/motor/runs":
                        self._json({"assigned": page.assign(data)})
                        return
                    if self.path == "/motor/formula":
                        self._json(motor_formula.preview(motor_schema.load(), data))
                        return
                    if self.path == "/motor/learning":
                        defaults = motor_schema.load()["learn_defaults"]
                        self._json(learning_settings.save(data, defaults))
                        return
                    if self.path == "/motor/settings":
                        motor_settings.save(data)
                        self._json({"saved": True})
                        return
                    if self.path == "/motor/force/session":
                        self._json(page.force.request(data))
                        return
                    response = page.motor.request(data)
                except (ValueError, OSError) as exc:
                    self._json({"error": str(exc)}, 400)
                    return
                if data.get("action") == "connect" and data.get("stream") is True:
                    self._motor_stream(response)
                    return
                self._json(response)

            def _motor_stream(self, session: dict) -> None:
                # Keep the session identifier out of URLs and proxy logs.
                token = session["token"]
                try:
                    self.connection.settimeout(1)
                    self.send_response(200)
                    self.send_header("Content-Type", "text/event-stream")
                    self.send_header("Cache-Control", "no-store, no-transform")
                    self.send_header("X-Accel-Buffering", "no")
                    self.end_headers()
                    self._write(f"data: {json.dumps(session)}\n\n".encode())
                    for batch in page.motor.stream(token):
                        self._write(f"data: {json.dumps(batch)}\n\n".encode())
                except (ClientGone, OSError):
                    pass
                finally:
                    page.motor.close(token)

            def _gzip(self) -> bool:
                encodings = self.headers.get("Accept-Encoding", "").lower()
                return any(token.strip() == "gzip" for token in encodings.split(","))

            def _movie(self, download: bool) -> None:
                # Phone browsers request byte ranges even for very short clips.
                try:
                    data = MOVIE.read_bytes()
                except FileNotFoundError:
                    self.send_error(404, "Render the clip with mise run showcase")
                    return
                size = len(data)
                part = re.fullmatch(r"bytes=(\d+)-(\d*)", self.headers.get("Range", ""))
                if part:
                    start = int(part[1])
                    end = min(int(part[2]), size - 1) if part[2] else size - 1
                    if start > end:
                        self.send_response(416)
                        self.send_header("Content-Range", f"bytes */{size}")
                        self.end_headers()
                        return
                    data = data[start : end + 1]
                    self.send_response(206)
                    self.send_header("Content-Range", f"bytes {start}-{end}/{size}")
                else:
                    self.send_response(200)
                self.send_header("Accept-Ranges", "bytes")
                self.send_header("Content-Type", "video/mp4")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(data)))
                if download:
                    self.send_header(
                        "Content-Disposition", 'attachment; filename="showcase.mp4"'
                    )
                self.end_headers()
                self.wfile.write(data)

            def _viewer(self, name: str) -> None:
                if name not in web_viewer.FILES:
                    self.send_error(404)
                    return
                path = page.viewer / name
                self.send_response(200)
                self.send_header("Content-Type", TYPES[path.suffix])
                self.send_header("Vary", "Accept-Encoding")
                compressed = page.compressed[name] if self._gzip() else None
                if compressed:
                    self.send_header("Content-Encoding", "gzip")
                size = len(compressed) if compressed else path.stat().st_size
                self.send_header("Content-Length", str(size))
                # The path carries the version, so it never changes.
                self.send_header("Cache-Control", "max-age=31536000, immutable")
                self.end_headers()
                if compressed:
                    self.wfile.write(compressed)
                    return
                with path.open("rb") as file:
                    shutil.copyfileobj(file, self.wfile)

            def _json(self, data: Any, code: int = 200) -> None:
                self._send(json.dumps(data).encode(), "application/json", code)

            def _depth_settings(self) -> None:
                body = self.rfile.read(int(self.headers.get("Content-Length", 0)))
                try:
                    changes = json.loads(body)
                    if "unit" in changes:
                        page.depth.set_unit(int(changes["unit"]))
                except (ValueError, TypeError) as error:
                    self._json({"error": str(error)}, 400)
                    return
                self._json(page.depth.status())

            def _depth(self, query: dict[str, list[str]]) -> None:
                """The camera's frames, each with the feed's status, and the
                status alone every `HEARTBEAT` while there is none."""
                port = query.get("port", [""])[0]
                if not port:
                    self._json({"error": "which port? see /depth/ports"}, 400)
                    return
                try:
                    unit = int(query["unit"][0]) if "unit" in query else None
                except ValueError as error:
                    self._json({"error": str(error)}, 400)
                    return
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                feed = page.depth
                try:
                    with feed.watch(port, unit):
                        seen = 0
                        while True:
                            seen, frame = feed.wait(seen, HEARTBEAT)
                            message: dict[str, Any] = {"status": feed.status()}
                            if frame:
                                message["frame"] = frame.to_dict()
                            self._write(f"data: {json.dumps(message)}\n\n".encode())
                except ValueError as error:
                    self._write(f'data: {{"error": "{error}"}}\n\n'.encode())
                except ClientGone:
                    pass

            def _send(
                self,
                body: bytes,
                content_type: str,
                code: int = 200,
                *,
                compressed: bool = False,
            ) -> None:
                self.send_response(code)
                self.send_header("Content-Type", content_type)
                if compressed:
                    self.send_header("Content-Encoding", "gzip")
                if urlsplit(self.path).path in (
                    "/motor",
                    "/motor/history",
                    "/motor/fitting",
                    "/motor/force",
                    "/motor/observer",
                ):
                    self.send_header(
                        "Content-Security-Policy",
                        "frame-ancestors 'none'; script-src 'self'; connect-src 'self'",
                    )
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
