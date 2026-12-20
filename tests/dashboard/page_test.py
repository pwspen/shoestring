import gzip
import json
import tempfile
import unittest
import urllib.error
import urllib.request
from pathlib import Path
from unittest.mock import MagicMock, patch

from robot.control.settings import LiveSettings, Settings
from robot.dashboard import rrd, web_viewer
from robot.dashboard.dashboard import Dashboard
from robot.dashboard.live import Live
from robot.dashboard.page import Page
from robot.depth import a010
from tests.depth.a010_test import FakeSerial, frame


class PageTest(unittest.TestCase):
    def setUp(self) -> None:
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.viewer = Path(folder.name)
        for name in web_viewer.FILES:
            (self.viewer / name).write_text(f"// {name}")
        self.api: str | None = None
        self.serial = FakeSerial()
        self.addCleanup(setattr, a010, "COMMAND_PAUSE", a010.COMMAND_PAUSE)
        a010.COMMAND_PAUSE = 0
        self.page = Page(
            "127.0.0.1",
            0,
            9876,
            lambda: self.api,
            lambda: self.viewer,
            depth=a010.Feed(lambda port: self.serial),
        )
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
        for path in ("dashboard", "parts.html", "bom", "depth", "angle", "motor"):
            self.assertIn(f'href="/{path}"'.encode(), home)
        self.assertNotIn(b"gravity", home)
        for path in ("dashboard.js", "parts.html", "bom", "depth.js", "angle", "motor"):
            self.assertIn(b'href="/"', self.get(path))
        self.assertIn(b"<h1>Bill of materials</h1>", self.get("bom"))
        self.assertIn(b"depth.js", self.get("depth"))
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

    def test_motor_rejects_cross_origin_and_plain_posts(self):
        self.assertIn(b"Hold to run", self.get("motor"))
        self.assertIn(b"/motor/session", self.get("motor.js"))
        self.assertEqual(self.post("motor/session", b"{}")[0], 403)
        for origin, extra, status in [
            ("https://example.org", {}, 403),
            ("https://example.org", {"X-Forwarded-Host": "example.org"}, 403),
            (self.url[:-1], {"Sec-Fetch-Site": "cross-site"}, 403),
            (self.url[:-1], {}, 400),
        ]:
            req = urllib.request.Request(
                self.url + "motor/session",
                b"{}",
                {"Origin": origin, "Content-Type": "application/json", **extra},
            )
            with self.assertRaises(urllib.error.HTTPError) as error:
                urllib.request.urlopen(req, timeout=3)
            self.assertEqual(error.exception.code, status)

    def test_motor_uses_the_robot_site_and_server_usb(self):
        for headers in (
            {"Host": "the-brain:7802", "Origin": "http://the-brain:7802"},
            {
                "Host": "127.0.0.1:7802",
                "Origin": "https://robot.example",
                "X-Forwarded-For": "192.0.2.1",
                "Sec-Fetch-Site": "same-origin",
            },
        ):
            page = urllib.request.Request(self.url + "motor", headers=headers)
            with urllib.request.urlopen(page, timeout=3) as response:
                self.assertIn(b"Connect server USB", response.read())
            request = urllib.request.Request(
                self.url + "motor/session",
                b'{"action":"connect","code":"test"}',
                {**headers, "Content-Type": "application/json"},
            )
            with (
                patch.object(
                    self.page.motor, "request", return_value={"token": "ok"}
                ) as connect,
                urllib.request.urlopen(request, timeout=3) as response,
            ):
                self.assertEqual(json.load(response), {"token": "ok"})
                connect.assert_called_once_with({"action": "connect", "code": "test"})
        self.assertNotIn(b"navigator.serial", self.get("motor.js"))

    def test_angle_uses_server_usb(self):
        angle = self.get("angle")
        self.assertIn(b"Connect server USB", angle)
        self.assertNotIn(b"navigator.serial", angle)

    def test_angle_stream_is_read_only(self):
        frame = (
            b"GATE_OFF frame=0x12F2 status=OK deg=0.09 good=44 invalid=1 magnetic=0\r\n"
        )
        reader = MagicMock()
        reader.read_until.side_effect = [
            b"unrelated\n",
            frame[:8],
            b"",
            frame[8:],
            OSError(),
        ]
        with patch("robot.dashboard.angle.connect", return_value=reader):
            request = urllib.request.Request(self.url + "angle/stream", method="POST")
            with urllib.request.urlopen(request, timeout=3) as response:
                self.assertEqual(response.read().lstrip(b"\n"), frame)
        reader.write.assert_not_called()
        reader.__exit__.assert_called_once()

    def test_compressed_viewer_and_live_update(self):
        request = urllib.request.Request(
            self.url + json.loads(self.get("config.json"))["viewer"].lstrip("/"),
            headers={"Accept-Encoding": "br,gzip"},
        )
        with urllib.request.urlopen(request) as reply:
            self.assertEqual(reply.headers["Content-Encoding"], "gzip")
            self.assertEqual(reply.headers["Vary"], "Accept-Encoding")
            self.assertEqual(gzip.decompress(reply.read()), b"// index.js")

        self.page.live = live = Live()
        live.put(rrd.Record(rrd.STORE, b"run", False, b"info"))
        live.put(rrd.Record(rrd.ARROW, b"run", False, b"x" * 2048, "/body"))
        request = urllib.request.Request(
            self.url + "live", headers={"Accept-Encoding": "gzip"}
        )
        with urllib.request.urlopen(request) as reply:
            cursor = reply.headers["X-Cursor"]
            self.assertEqual(
                gzip.decompress(reply.read()), rrd.HEADER + b"info" + b"x" * 2048
            )
        live.put(rrd.Record(rrd.ARROW, b"run", False, b"new", "/body"))
        self.assertEqual(self.get("live?after=" + cursor), rrd.HEADER + b"new")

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

    def test_depth_camera(self) -> None:
        self.assertIsInstance(json.loads(self.get("depth/ports")), list)
        with self.assertRaises(urllib.error.HTTPError) as missing:
            self.get("depth/events")
        self.assertEqual(missing.exception.code, 400)
        url = self.url + "depth/events?port=/dev/ttyUSB3&unit=4"
        with urllib.request.urlopen(url, timeout=5) as events:
            self.serial.send(a010.encode(frame(7)))
            while True:
                message = json.loads(events.readline().removeprefix(b"data: "))
                self.assertEqual(message["status"]["port"], "/dev/ttyUSB3")
                self.assertEqual(message["status"]["unit"], 4)
                if "frame" in message:
                    break
            self.assertEqual(message["frame"], frame(7).to_dict())
            status, body = self.post("depth/settings", b'{"unit": 2}')
            self.assertEqual((status, body["unit"]), (200, 2))
            self.assertEqual(self.serial.writes[-1], b"AT+UNIT=2\r")
            self.assertEqual(self.post("depth/settings", b'{"unit": 12}')[0], 400)
        self.page.close()
        self.assertTrue(self.serial.closed)


if __name__ == "__main__":
    unittest.main()
