import gzip
import json
import queue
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
from tests.dashboard.motor_test import ADJUSTABLE, CONFIG, REPORT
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
        db = patch("robot.dashboard.motor_runs.DATABASE", self.viewer / "runs.sqlite3")
        db.start()
        self.addCleanup(db.stop)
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

    def test_shared_motor_defaults_are_independent_of_usb(self):
        values = dict(ADJUSTABLE, vp=1200, goals=[50, -5500, 2000], idle_ma=12.5)
        del values["goal"], values["ms"]
        path = self.viewer / "config.json"

        def save(data):
            req = urllib.request.Request(
                self.url + "motor/settings",
                json.dumps(data).encode(),
                headers={"Content-Type": "application/json", "Origin": self.url[:-1]},
            )
            with urllib.request.urlopen(req, timeout=5) as res:
                return json.load(res)

        with (
            patch("robot.dashboard.motor_settings.CONFIG", path),
            patch.object(self.page.motor, "request") as usb,
        ):
            self.assertIsNone(json.loads(self.get("motor/settings")))
            self.assertEqual(self.post("motor/settings", b"{}")[0], 403)
            self.assertEqual(save(values), {"saved": True})
            self.assertEqual(json.loads(path.read_text()), values)
            values.update(response=500, observer=10, sustain=100)
            self.assertEqual(save(values), {"saved": True})
            for bad in (
                {"sustain": 201},
                {"b0": 1000},
                {"response": 99},
                {"observer": 51},
                {"goals": [201, 0, 0]},
                {"goals": [0, 0, 90000]},
                {"vp": 10001},
                {"mode": True},
                {"action": "start"},
                {"ms": 50},
                {"idle_ma": -1},
            ):
                with self.assertRaises(urllib.error.HTTPError) as caught:
                    save(values | bad)
                self.assertEqual(caught.exception.code, 400)
            self.assertEqual(json.loads(self.get("motor/settings")), values)
            usb.assert_not_called()

    def test_motor_page_uses_a_momentary_control(self):
        html = self.get("motor")
        self.assertIn(b"Hold to run", html)
        self.assertIn(b'aria-keyshortcuts="Space"', html)
        self.assertNotIn(b'type="checkbox"', html)
        self.assertNotIn(b'id="ms"', html)

    def test_motor_percentages_keep_physical_inputs(self):
        html = self.get("motor")
        controls = html.split(b'<fieldset id="config">')[1].split(b"</fieldset>")[0]
        self.assertNotIn(b"<details", controls)
        self.assertIn(b'id="target"', controls)
        self.assertIn(b'type="range" id="slider"', controls)
        for field in ("ma", "mv", "md", "mrpm", "travel", "accel"):
            suffix = "pct" if field in ("ma", "mv", "md") else "slider"
            self.assertIn(f'id="{field}" type="number"'.encode(), controls)
            self.assertIn(f'type="range" id="{field}-{suffix}"'.encode(), controls)
        actions = html.split(b'<div class="actions">')[1].split(b"</aside>")[0]
        for button in ("test", "hold", "stop"):
            self.assertIn(f'id="{button}"'.encode(), actions)
        self.assertIn(b"100% = 7 A", html)
        self.assertIn(b"350 W", html)

    def test_motor_serves_local_uplot_and_scrubber(self):
        html = self.get("motor")
        self.assertIn(b'src="/uPlot.iife.min.js"', html)
        self.assertIn(b'href="/uPlot.min.css"', html)
        self.assertIn(b"Freeze plot", html)
        self.assertIn(b".u-cursor-x", self.get("uPlot.min.css"))
        self.assertIn(b"motor-chart.js", self.get("motor.js"))
        self.assertIn(b"stopRecorder", self.get("motor-trace.js"))
        self.assertIn(b"window.uPlot", self.get("motor-chart.js"))
        script = self.get("uPlot.iife.min.js")
        self.assertIn(b"var uPlot=", script)
        request = urllib.request.Request(
            self.url + "uPlot.iife.min.js", headers={"Accept-Encoding": "gzip"}
        )
        with urllib.request.urlopen(request, timeout=5) as response:
            self.assertEqual(response.headers["Content-Encoding"], "gzip")
            self.assertEqual(response.headers.get_content_type(), "text/javascript")
            self.assertEqual(gzip.decompress(response.read()), script)

    def test_motor_can_read_latched_tracking_fault_without_starting(self):
        html = self.get("motor")
        for text in (b"TRACK_Q", b"TRACK_DQ", b"160 mA", b"180 mA", b"Warnings"):
            self.assertIn(text, html)
        reports = queue.Queue()
        reports.put(b"XDRIVE DFU1 GATE_OFF servo\n")
        reports.put(
            b"SERVO2 40000 5 0 0 1616 0 -1443 -43 52 200 1563 6230 30000 20 TRACK_Q\r\n"
        )
        port = MagicMock()
        port.read_until.side_effect = lambda size: reports.get(timeout=3)
        port.close.side_effect = lambda: reports.put(b"")
        request = urllib.request.Request(
            self.url + "motor/session",
            b'{"action":"connect","stream":true}',
            {"Origin": self.url[:-1], "Content-Type": "application/json"},
        )
        with (
            patch("robot.dashboard.motor.connect", return_value=port),
            urllib.request.urlopen(request, timeout=3) as stream,
        ):
            token = json.loads(stream.readline().removeprefix(b"data: "))["token"]
            stream.readline()
            event = json.loads(stream.readline().removeprefix(b"data: "))
            self.page.motor.close(token)
        sample = event["samples"][-1]
        keys = ("fault", "target", "q", "d", "speed", "bus", "warnings")
        self.assertEqual(
            tuple(sample[k] for k in keys), ("TRACK_Q", 200, -43, 52, -1443, 1563, 20)
        )
        port.write.assert_not_called()

    def test_motor_rejects_cross_origin_and_plain_posts(self):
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
                b'{"action":"connect","stream":true}',
                {**headers, "Content-Type": "application/json"},
            )
            with (
                patch.object(
                    self.page.motor, "request", return_value={"token": "ok"}
                ) as connect,
                patch.object(
                    self.page.motor, "stream", return_value=[{"samples": [1]}]
                ) as stream,
                patch.object(self.page.motor, "close") as close,
                urllib.request.urlopen(request, timeout=3) as response,
            ):
                self.assertEqual(
                    response.headers.get_content_type(), "text/event-stream"
                )
                self.assertEqual(
                    response.read().splitlines(),
                    [b'data: {"token": "ok"}', b"", b'data: {"samples": [1]}', b""],
                )
                connect.assert_called_once_with({"action": "connect", "stream": True})
                stream.assert_called_once_with("ok")
                close.assert_called_once_with("ok")
        self.assertNotIn(b"password", self.get("motor"))
        self.assertNotIn(b"navigator.serial", self.get("motor.js"))

    def test_history_is_read_only_and_independent_of_usb(self):
        with patch.object(self.page.motor, "request") as usb:
            self.assertIn(b"/motor/history", self.get("motor"))
            html = self.get("motor/history")
            self.assertNotIn(b"Hold to run", html)
            self.assertNotIn(b"/motor.js", html)
            self.assertIn(b"Download CSV", html)
            self.assertIn(b"motorChart", self.get("motor-history.js"))
            self.assertIn(b".trace", self.get("motor-chart.css"))
            self.assertEqual(json.loads(self.get("motor/runs"))["runs"], [])
            usb.assert_not_called()

    def test_motor_stream_and_commands_share_the_paired_usb_session(self):
        reports = queue.Queue()
        reports.put(b"XDRIVE DFU1 GATE_OFF servo\n")
        reports.put(REPORT)
        port = MagicMock()
        port.read_until.side_effect = lambda size: reports.get(timeout=3)
        port.write.side_effect = len
        port.close.side_effect = lambda: reports.put(b"")

        def send(action, **fields):
            request = urllib.request.Request(
                self.url + "motor/session",
                json.dumps({"action": action, "stream": True, **fields}).encode(),
                {"Origin": self.url[:-1], "Content-Type": "application/json"},
            )
            return urllib.request.urlopen(request, timeout=3)

        with (
            patch("robot.dashboard.motor.connect", return_value=port),
            send("connect") as stream,
        ):

            def event():
                data = json.loads(stream.readline().removeprefix(b"data: "))
                self.assertEqual(stream.readline(), b"\n")
                return data

            token = event()["token"]
            idle = event()["samples"][-1]
            with send(
                "start",
                seq=1,
                token=token,
                tick=idle["tick"],
                settings=CONFIG,
            ) as reply:
                self.assertEqual(json.load(reply), {})
            self.assertTrue(
                port.write.call_args.args[0].startswith(b"!\nRUN SERVO2 30000 ")
            )
            reports.put(b"SERVO2 30400 2 0 1 1616 0 0 0 0 0 1564 3300 30000 0 OK\r\n")
            ack = event()["samples"][-1]
            with send("keep", seq=2, token=token, tick=ack["tick"], run=ack["run"]):
                port.write.assert_called_with(b"KEEP 30400 30000\n")
            with send("stop", seq=3, token=token):
                port.write.assert_called_with(b"STOP\n")
            reports.put(b"SERVO2 30800 0 1 1 1616 0 0 0 0 0 1564 3300 30000 0 OK\r\n")
            self.assertEqual(event()["samples"][-1]["state"], "idle")
            with send("disconnect", seq=4, token=token):
                port.close.assert_called_once()
            self.assertEqual(event(), {"error": "Disconnected"})

        self.page.runs.pending.join()
        (summary,) = json.loads(self.get("motor/runs"))["runs"]
        self.assertNotIn("samples", summary)
        self.assertEqual(summary["settings"], CONFIG)
        self.assertEqual(summary["stop"]["reason"], "Dashboard")
        self.assertEqual(summary["outcome"], "Idle · gate unconfirmed")
        body = self.get("motor/runs?id=" + summary["id"])
        self.assertNotIn(token.encode(), body)
        self.assertEqual(
            [s["state"] for s in json.loads(body)["runs"][0]["samples"]],
            ["offsets", "idle"],
        )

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
