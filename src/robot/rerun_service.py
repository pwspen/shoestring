"""The rerun server every run streams to (`uv run main rerun`, the project's
service), and the file through which runs find it. See viewer.md.

The server writes its addresses to `state_file()` while it runs, so a run
started from any shell or checkout on the machine connects without flags.
Its page on $PORT is a small front to rerun's web viewer that points a bare
`/` at the stream, so the plain address opens the live view.
"""

import json
import os
import shutil
import signal
import socket
import subprocess
import sys
import threading
from collections.abc import Mapping
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import TypedDict
from urllib.error import HTTPError, URLError
from urllib.parse import parse_qs, quote, urlsplit
from urllib.request import Request, urlopen

import rerun_cli

# The page is served on the tailnet, whose browsers rerun's gRPC server
# refuses unless their origin is allowed; it allows localhost by itself.
TAILNET_ORIGIN = "https://*.ts.net:*"


class Service(TypedDict):
    address: str  # what runs stream to
    page: str  # the web viewer, already pointed at that stream


def state_file(env: Mapping[str, str] = os.environ) -> Path:
    state = env.get("XDG_STATE_HOME") or Path.home() / ".local" / "state"
    return Path(state) / "robot" / "rerun.json"


def local(host: str) -> str:
    """Where this machine reaches a server bound to `host`."""
    return "127.0.0.1" if host in ("", "0.0.0.0", "::") else host


def describe(host: str, port: int, grpc_port: int) -> Service:
    """The addresses of a server bound to `host`, as seen from this machine."""
    host = local(host)
    address = f"rerun+http://{host}:{grpc_port}/proxy"
    return {"address": address, "page": f"http://{host}:{port}/?url={quote(address)}"}


# The browser builds the stream's address from the one it used for the page:
# the same scheme and host, the gRPC port. exo publishes each port on the
# tailnet under its own number, over https.
POINT = """<!doctype html><title>Rerun Viewer</title><script>
location.replace("/?url=" + encodeURIComponent("rerun+" +
  location.protocol.slice(0, -1) + "://" + location.hostname + ":{grpc}/proxy"));
</script>"""
# Per connection, not to forward.
HOP = {"connection", "keep-alive", "transfer-encoding", "upgrade", "te", "trailer"}


def front(bind: tuple[str, int], viewer: str, grpc_port: int) -> ThreadingHTTPServer:
    """An HTTP server on `bind` that sends `/` without `?url=` to the
    stream and passes every other request on to rerun's web viewer at
    `viewer` (http://host:port)."""
    point = POINT.format(grpc=grpc_port).encode()

    class Front(BaseHTTPRequestHandler):
        def do_GET(self) -> None:
            self.serve(body=True)

        def do_HEAD(self) -> None:
            self.serve(body=False)

        def serve(self, body: bool) -> None:
            url = urlsplit(self.path)
            if url.path == "/" and "url" not in parse_qs(url.query):
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(point)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                if body:
                    self.wfile.write(point)
                return
            headers = {
                k: v
                for k, v in self.headers.items()
                if k.lower() in ("accept", "accept-encoding", "range")
            }
            request = Request(viewer + self.path, headers=headers, method=self.command)
            try:
                response = urlopen(request, timeout=10)
            except HTTPError as error:
                response = error
            except URLError:
                self.send_error(502, "rerun's web viewer isn't answering")
                return
            with response:
                self.send_response(response.status or 502)
                for key, value in response.headers.items():
                    if key.lower() not in HOP:
                        self.send_header(key, value)
                self.end_headers()
                if body:
                    shutil.copyfileobj(response, self.wfile)

        def log_message(self, format: str, *args: object) -> None:
            pass  # the service's log is rerun's

    return ThreadingHTTPServer(bind, Front)


def free_port(host: str) -> int:
    with socket.create_server((host, 0)) as probe:
        return probe.getsockname()[1]


def running(path: Path | None = None) -> Service | None:
    """The service written to the state file, if its gRPC port answers."""
    try:
        service: Service = json.loads((path or state_file()).read_text())
        url = urlsplit(service["address"])
        with socket.create_connection((url.hostname, url.port), timeout=0.2):
            return service
    except (OSError, ValueError, KeyError, TypeError):
        return None


def serve(env: Mapping[str, str] = os.environ) -> None:
    """Run rerun's server with its web viewer, on exo's $HOST, $PORT and
    $GRPC_PORT or rerun's own defaults, advertised in the state file."""
    host = env.get("HOST", "127.0.0.1")
    port, grpc_port = int(env.get("PORT", 9090)), int(env.get("GRPC_PORT", 9876))
    viewer_port = free_port(local(host))  # rerun's own page, behind the front
    command = [
        # The binary itself: the `rerun` script would leave it running when
        # it's stopped.
        str(Path(rerun_cli.__file__).with_name("rerun")),
        "--serve-web",
        f"--bind={host}",
        f"--web-viewer-port={viewer_port}",
        f"--port={grpc_port}",
        f"--cors-allow-origin={TAILNET_ORIGIN}",
        # The server buffers the stream for late viewers; bounded, as a
        # service runs for weeks.
        "--server-memory-limit=1GB",
    ]
    service = describe(host, port, grpc_port)
    path = state_file(env)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    page = front((host, port), f"http://{local(host)}:{viewer_port}", grpc_port)
    threading.Thread(target=page.serve_forever, daemon=True).start()
    server = subprocess.Popen(command)
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(service))
        print(
            f"Runs stream to {service['address']}; view at {service['page']}",
            flush=True,
        )
        server.wait()
    finally:
        page.shutdown()
        server.terminate()
        server.wait()
        # Unless another server has taken over the file since.
        if path.exists() and json.loads(path.read_text()) == service:
            path.unlink()
