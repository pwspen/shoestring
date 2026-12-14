import json
import socket
import tempfile
import threading
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import urlopen

from robot.rerun_service import describe, front, running, state_file


class DescribeTest(unittest.TestCase):
    def test_page_points_at_the_stream(self) -> None:
        self.assertEqual(
            describe("127.0.0.1", 7802, 7803),
            {
                "address": "rerun+http://127.0.0.1:7803/proxy",
                "page": "http://127.0.0.1:7802/?url=rerun%2Bhttp%3A//127.0.0.1%3A7803/proxy",
            },
        )

    def test_a_wildcard_bind_is_reached_on_localhost(self) -> None:
        page = describe("0.0.0.0", 1, 2)["page"]
        self.assertTrue(page.startswith("http://127.0.0.1:1/"))


class Viewer(BaseHTTPRequestHandler):
    """Stands in for rerun's web viewer: echoes the path, 404s `/missing`."""

    def do_GET(self) -> None:
        body = self.path.encode()
        self.send_response(404 if self.path == "/missing" else 200)
        self.send_header("Content-Type", "application/wasm")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, format: str, *args: object) -> None:
        pass


class FrontTest(unittest.TestCase):
    def serve(self, server: ThreadingHTTPServer) -> str:
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        return f"http://127.0.0.1:{server.server_address[1]}"

    def setUp(self) -> None:
        viewer = self.serve(ThreadingHTTPServer(("127.0.0.1", 0), Viewer))
        self.page = self.serve(front(("127.0.0.1", 0), viewer, 7803))

    def get(self, path: str) -> tuple[int, str, str]:
        try:
            with urlopen(self.page + path) as response:
                kind = response.headers["Content-Type"]
                return response.status, kind, response.read().decode()
        except HTTPError as error:
            return error.code, error.headers["Content-Type"], error.read().decode()

    def test_a_bare_page_points_the_browser_at_the_stream(self) -> None:
        for path in ("/", "/?persist=0"):
            status, kind, body = self.get(path)
            self.assertEqual((status, kind), (200, "text/html; charset=utf-8"))
            self.assertIn('location.hostname + ":7803/proxy"', body)
            self.assertIn("location.protocol", body)

    def test_everything_else_is_rerun_s_own(self) -> None:
        for path in ("/?url=rerun%2Bhttp%3A//h%3A1/proxy", "/re_viewer_bg.wasm"):
            self.assertEqual(self.get(path), (200, "application/wasm", path))
        self.assertEqual(self.get("/missing")[0], 404)

    def test_a_viewer_that_isn_t_up_is_a_bad_gateway(self) -> None:
        with socket.create_server(("127.0.0.1", 0)) as gone:
            port = gone.getsockname()[1]
        self.page = self.serve(front(("127.0.0.1", 0), f"http://127.0.0.1:{port}", 1))
        self.assertEqual(self.get("/x")[0], 502)


class RunningTest(unittest.TestCase):
    def setUp(self) -> None:
        self.dir = tempfile.TemporaryDirectory()
        self.path = Path(self.dir.name) / "rerun.json"

    def tearDown(self) -> None:
        self.dir.cleanup()

    def write(self, port: int) -> None:
        self.path.write_text(json.dumps(describe("127.0.0.1", 1, port)))

    def test_found_while_its_port_answers(self) -> None:
        with socket.create_server(("127.0.0.1", 0)) as server:
            self.write(server.getsockname()[1])
            service = running(self.path)
        self.assertIsNotNone(service)
        self.assertIn("/proxy", service["address"] if service else "")

    def test_a_stale_file_is_ignored(self) -> None:
        with socket.create_server(("127.0.0.1", 0)) as server:
            port = server.getsockname()[1]
        self.write(port)
        self.assertIsNone(running(self.path))

    def test_no_or_broken_file_is_none(self) -> None:
        self.assertIsNone(running(self.path))
        self.path.write_text("{")
        self.assertIsNone(running(self.path))

    def test_state_file_follows_xdg(self) -> None:
        self.assertEqual(
            state_file({"XDG_STATE_HOME": "/s"}), Path("/s/robot/rerun.json")
        )


if __name__ == "__main__":
    unittest.main()
