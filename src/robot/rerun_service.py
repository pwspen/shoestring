"""The rerun server every run streams to (`uv run main rerun`, the project's
service), and the file through which runs find it. See viewer.md.

The server writes its addresses to `state_file()` while it runs, so a run
started from any shell or checkout on the machine connects without flags.
"""

import json
import os
import signal
import socket
import subprocess
import sys
from collections.abc import Mapping
from pathlib import Path
from typing import TypedDict
from urllib.parse import quote, urlsplit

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


def describe(host: str, port: int, grpc_port: int) -> Service:
    """The addresses of a server bound to `host`, as seen from this machine."""
    if host in ("", "0.0.0.0", "::"):
        host = "127.0.0.1"
    address = f"rerun+http://{host}:{grpc_port}/proxy"
    return {"address": address, "page": f"http://{host}:{port}/?url={quote(address)}"}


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
    command = [
        # The binary itself: the `rerun` script would leave it running when
        # it's stopped.
        str(Path(rerun_cli.__file__).with_name("rerun")),
        "--serve-web",
        f"--bind={host}",
        f"--web-viewer-port={port}",
        f"--port={grpc_port}",
        f"--cors-allow-origin={TAILNET_ORIGIN}",
        # The server buffers the stream for late viewers; bounded, as a
        # service runs for weeks.
        "--server-memory-limit=1GB",
    ]
    service = describe(host, port, grpc_port)
    path = state_file(env)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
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
        server.terminate()
        server.wait()
        # Unless another server has taken over the file since.
        if path.exists() and json.loads(path.read_text()) == service:
            path.unlink()
