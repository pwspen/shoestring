import json
import tempfile
import unittest
import urllib.error
import urllib.request
from pathlib import Path

from robot.control.settings import LiveSettings, Settings
from robot.dashboard import web_viewer
from robot.dashboard.dashboard import Dashboard
from robot.dashboard.page import Page


class PageTest(unittest.TestCase):
    def setUp(self) -> None:
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.viewer = Path(folder.name)
        for name in web_viewer.FILES:
            (self.viewer / name).write_text(f"// {name}")
        self.api: str | None = None
        self.page = Page("127.0.0.1", 0, 9876, lambda: self.api, lambda: self.viewer)
        self.addCleanup(self.page.close)
        self.url = f"http://127.0.0.1:{self.page.server.server_port}/"

    def get(self, path: str) -> bytes:
        with urllib.request.urlopen(self.url + path, timeout=5) as response:
            return response.read()

    def post(self, path: str, body: bytes) -> tuple[int, dict[str, object]]:
        request = urllib.request.Request(self.url + path, body, method="POST")
        try:
            with urllib.request.urlopen(request, timeout=5) as response:
                return response.status, json.loads(response.read())
        except urllib.error.HTTPError as error:
            return error.code, json.loads(error.read())

    def test_home_links_to_the_tools_without_a_run(self) -> None:
        home = self.get("")
        self.assertNotIn(b"dashboard.js", home)
        for path in ("dashboard", "parts.html", "bom"):
            self.assertIn(f'href="/{path}"'.encode(), home)
        self.assertNotIn(b"gravity", home)
        for path in ("dashboard.js", "parts.html", "bom"):
            self.assertIn(b'href="/"', self.get(path))
        self.assertIn(b"<h1>Bill of materials</h1>", self.get("bom"))
        with self.assertRaises(urllib.error.HTTPError):
            self.get("gravity")

    def test_serves_the_page_and_the_viewer(self) -> None:
        self.assertIn(b"dashboard.js", self.get("dashboard"))
        self.assertIn(b"parts.html", self.get("dashboard.js"))
        self.assertIn(b"Mass and joint inertia", self.get("parts.html"))
        self.assertIn(b"EventSource", self.get("dashboard.js"))
        config = json.loads(self.get("config.json"))
        self.assertEqual(config["grpc_port"], 9876)
        self.assertEqual(self.get(config["viewer"].lstrip("/")), b"// index.js")
        with self.assertRaises(urllib.error.HTTPError):
            self.get(config["viewer"].replace("index.js", "secrets").lstrip("/"))

    def test_actions_without_a_run(self) -> None:
        status, body = self.post("settings", b"{}")
        self.assertEqual(status, 503)
        self.assertIn("uv run main", str(body["error"]))

    def test_relays_actions_and_events_to_the_run(self) -> None:
        settings = LiveSettings(Settings(fps=60, load_limit=95, grip_limit=None))
        run = Dashboard(
            0, {"/settings": lambda changes: settings.update(changes).to_dict()}
        )
        self.addCleanup(run.close)
        self.api = run.url
        status, body = self.post("settings", b'{"load_limit": 80}')
        self.assertEqual((status, body["load_limit"]), (200, 80))
        self.assertEqual(self.post("settings", b'{"fps": 999}')[0], 400)
        run.publish({"t": 1.0, "joints": {}}, force=True)
        with urllib.request.urlopen(self.url + "events", timeout=5) as events:
            line = events.readline()
        self.assertEqual(
            json.loads(line.removeprefix(b"data: ")), {"t": 1.0, "joints": {}}
        )

    def test_events_without_a_run(self) -> None:
        with urllib.request.urlopen(self.url + "events", timeout=5) as events:
            self.assertEqual(events.readline(), b'data: {"process": null}\n')


if __name__ == "__main__":
    unittest.main()
