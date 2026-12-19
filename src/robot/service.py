"""The project's service (`uv run main rerun`): rerun's gRPC server, which every
run streams to, and the dashboard page, which shows that stream next to the
controls of whichever run is going. See viewer.md and dashboard/dashboard.md.

Both ends find each other through small JSON files in `state_dir()`: the
service advertises its addresses in `rerun.json`, a supervised run its control
API in `run.json`. Each is removed when its writer exits, and only trusted
while the address in it answers.
"""

import json
import os
import signal
import socket
import subprocess
import sys
import threading
import time
from collections.abc import Iterator, Mapping
from contextlib import contextmanager
from pathlib import Path
from typing import Any, TypedDict
from urllib.parse import urlsplit

import rerun_cli

from robot.dashboard import DASHBOARD_PATH

# The page is served on the tailnet, whose browsers rerun's gRPC server
# refuses unless their origin is allowed; it allows localhost by itself.
TAILNET_ORIGIN = "https://*.ts.net:*"


class Service(TypedDict):
    address: str  # what runs stream to
    page: str  # the dashboard


def state_dir(env: Mapping[str, str] = os.environ) -> Path:
    state = env.get("XDG_STATE_HOME") or Path.home() / ".local" / "state"
    return Path(state) / "robot"


def state_file(name: str, env: Mapping[str, str] = os.environ) -> Path:
    return state_dir(env) / f"{name}.json"


@contextmanager
def advertise(path: Path, data: Mapping[str, Any]) -> Iterator[None]:
    """Write `data` to `path` while the block runs."""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data))
    try:
        yield
    finally:
        try:
            # Unless another process has taken over the file since.
            if json.loads(path.read_text()) == data:
                path.unlink()
        except (OSError, ValueError):
            pass


def read(path: Path, key: str) -> dict[str, Any] | None:
    """The file's contents if the URL under `key` answers, else None."""
    try:
        data = json.loads(path.read_text())
        url = urlsplit(data[key])
        with socket.create_connection((url.hostname, url.port), timeout=0.2):
            return data
    except (OSError, ValueError, KeyError, TypeError):
        return None


def describe(
    host: str, port: int, grpc_port: int, published: str | None = None
) -> Service:
    """The addresses of a service bound to `host`: runs stream to it on this
    machine, people open the page at `published`, the tailnet name exo
    publishes the port under, else here too."""
    if host in ("", "0.0.0.0", "::"):
        host = "127.0.0.1"
    origin = f"https://{published}:{port}" if published else f"http://{host}:{port}"
    return {
        "address": f"rerun+http://{host}:{grpc_port}/proxy",
        "page": origin + DASHBOARD_PATH,
    }


def tailnet_name() -> str | None:
    """This machine's name on the tailnet, e.g. `brain.tail1234.ts.net`, or
    None without tailscale."""
    try:
        status = subprocess.run(
            ["tailscale", "status", "--json"],
            capture_output=True,
            timeout=5,
            check=True,
        )
        name = json.loads(status.stdout)["Self"]["DNSName"].rstrip(".")
        return name or None
    except (OSError, subprocess.SubprocessError, ValueError, KeyError, TypeError):
        return None


def running(path: Path | None = None) -> Service | None:
    """The service on this machine, if it's up."""
    data = read(path or state_file("rerun"), "address")
    return Service(address=data["address"], page=data["page"]) if data else None


def run_api(path: Path | None = None) -> str | None:
    """The control API of the supervised run on this machine, if one is up."""
    data = read(path or state_file("run"), "api")
    return data["api"] if data else None


def wait_for(
    address: str, server: subprocess.Popen[bytes], timeout: float = 30
) -> None:
    """Until `address` takes connections; raises if `server` exits first."""
    url = urlsplit(address)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if server.poll() is not None:
            raise RuntimeError(f"rerun's server exited with code {server.returncode}")
        try:
            with socket.create_connection((url.hostname, url.port), timeout=0.2):
                return
        except OSError:
            time.sleep(0.1)
    raise RuntimeError(f"rerun's server didn't take connections at {address}")


def serve(env: Mapping[str, str] = os.environ) -> None:
    """Run rerun's gRPC server and the dashboard page, on exo's $HOST, $PORT
    and $GRPC_PORT or rerun's and the dashboard's own defaults."""
    from robot.dashboard.live import Live
    from robot.dashboard.page import Page  # imports the viewer download

    host = env.get("HOST", "127.0.0.1")
    port, grpc_port = int(env.get("PORT", 9090)), int(env.get("GRPC_PORT", 9876))
    # exo sets $PORT and publishes it on the tailnet under the same number; a
    # service started by hand is only on this machine.
    published = tailnet_name() if "PORT" in env else None
    command = [
        # The binary itself: the `rerun` script would leave it running when
        # it's stopped.
        str(Path(rerun_cli.__file__).with_name("rerun")),
        "--serve-grpc",
        f"--bind={host}",
        f"--port={grpc_port}",
        f"--cors-allow-origin={TAILNET_ORIGIN}",
        # Bound native client replay. The dashboard has one local reader
        # and sends its own snapshots to late arrivals.
        "--server-memory-limit=20MB",
    ]
    service = describe(host, port, grpc_port, published)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    server = subprocess.Popen(command)
    page = None
    live = Live()
    try:
        # A page that reconnects after a restart reopens the stream at once,
        # so it only comes up once the stream is there.
        wait_for(service["address"], server)
        local = urlsplit(service["address"]).hostname
        threading.Thread(
            target=live.follow, args=(local, grpc_port), daemon=True
        ).start()
        page = Page(host, port, grpc_port, run_api, live=live)
        with advertise(state_file("rerun", env), service):
            print(
                f"Runs stream to {service['address']}; dashboard at {service['page']}",
                flush=True,
            )
            server.wait()
    finally:
        live.stopped.set()
        if page:
            page.close()
        server.terminate()
        server.wait()
