import gzip
import json
import queue
import re
import tempfile
import unittest
import urllib.error
import urllib.request
from dataclasses import asdict
from pathlib import Path
from unittest.mock import MagicMock, patch

from robot.control.settings import LiveSettings, Settings
from robot.dashboard import motor_schema, rrd, web_viewer
from robot.dashboard.dashboard import Dashboard
from robot.dashboard.live import Live
from robot.dashboard.motor_fields import LAYOUT
from robot.dashboard.page import Page
from robot.depth import a010
from robot.rust_report import Sample
from tests.dashboard.fitting_test import arc
from tests.dashboard.friction_test import fixture as friction_fixture
from tests.dashboard.gravity_test import turns
from tests.dashboard.motor_fit_test import motion, probe
from tests.dashboard.motor_test import CONFIG, OFFSETS, REPORT
from tests.dashboard.rust_motor_test import checked
from tests.dashboard.server import LocalServer
from tests.depth.a010_test import FakeSerial, frame


class PageTest(unittest.TestCase):
    def setUp(self) -> None:
        self.enterContext(
            patch("robot.dashboard.page.ThreadingHTTPServer", LocalServer)
        )
        self.enterContext(
            patch("robot.dashboard.dashboard.ThreadingHTTPServer", LocalServer)
        )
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

    def test_showcase_download_and_playback(self):
        url = self.url + "showcase.mp4"
        movie = self.viewer / "showcase.mp4"
        with patch("robot.dashboard.page.MOVIE", movie):
            with self.assertRaises(urllib.error.HTTPError) as missing:
                self.get("showcase.mp4")
            self.assertEqual(missing.exception.code, 404)
            movie.write_bytes(b"abcdef")
            with urllib.request.urlopen(url + "?download", timeout=5) as response:
                self.assertEqual(response.headers.get_filename(), movie.name)
                self.assertEqual(response.headers.get_content_type(), "video/mp4")
                self.assertEqual(response.read(), b"abcdef")
            for requested, expected in [("1-2", b"bc"), ("3-", b"def")]:
                request = urllib.request.Request(
                    url, headers={"Range": "bytes=" + requested}
                )
                with urllib.request.urlopen(request, timeout=5) as response:
                    self.assertEqual(response.status, 206)
                    self.assertEqual(response.read(), expected)
            with self.assertRaises(urllib.error.HTTPError) as missing:
                urllib.request.urlopen(
                    urllib.request.Request(url, headers={"Range": "bytes=6-"}),
                    timeout=5,
                )
            self.assertEqual(missing.exception.code, 416)

    def test_optional_finger_kit(self):
        with patch("robot.dashboard.page.FINGER_KIT", self.viewer):
            with self.assertRaises(urllib.error.HTTPError) as missing:
                self.get("finger-v0.zip")
            self.assertEqual(missing.exception.code, 404)
            (self.viewer / "finger-v0.zip").write_bytes(b"kit")
            (self.viewer / "section.svg").write_bytes(b"diagram")
            self.assertEqual(self.get("finger-v0.zip"), b"kit")
            self.assertEqual(self.get("finger-v0.svg"), b"diagram")

    def test_home_links_to_the_tools_without_a_run(self) -> None:
        home = self.get("")
        self.assertNotIn(b"dashboard.js", home)
        for path in ("dashboard", "parts.html", "bom", "depth", "motor"):
            self.assertIn(f'href="/{path}"'.encode(), home)
        self.assertNotIn(b"gravity", home)
        for path in ("dashboard.js", "parts.html", "bom", "depth.js", "motor"):
            self.assertIn(b'href="/"', self.get(path))
        self.assertIn(b"<h1>Bill of materials</h1>", self.get("bom"))
        self.assertIn(b"depth.js", self.get("depth"))
        with self.assertRaises(urllib.error.HTTPError):
            self.get("gravity")

    def test_swing_preview_cannot_command_usb(self):
        with patch.object(self.page.motor, "request") as usb:
            self.assertIn(b'href="/motor/swing"', self.get(""))
            self.assertIn(b"/swing.js", self.get("motor/swing"))
            self.assertIn(b"/motor/swing/plan", self.get("swing.js"))
            request = urllib.request.Request(
                self.url + "motor/swing/plan",
                b'{"optimize":false}',
                headers={
                    "Origin": self.url.rstrip("/"),
                    "Content-Type": "application/json",
                },
            )
            with urllib.request.urlopen(request, timeout=20) as response:
                result = json.load(response)
            self.assertTrue(result["passed"])
            self.assertEqual(result["frames"][0], [0] * 5)
            self.assertIn("Stress", result["results"])
            usb.assert_not_called()

    def test_pendulum_maps_are_offline(self):
        with patch.object(self.page.motor, "request") as usb:
            self.assertIn(b'href="/motor/pendulum"', self.get(""))
            self.assertIn(b"/pendulum.js", self.get("motor/pendulum"))
            self.assertIn(b"/pendulum.json", self.get("pendulum.js"))
            self.assertTrue(json.loads(self.get("pendulum.json"))["results"])
            self.assertTrue(self.get("motor/pendulum/pendulum.zip").startswith(b"PK"))
            usb.assert_not_called()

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
            schema = motor_schema.load()
            values = schema["defaults"]
            shared, profiles = values["shared"], values["modes"]
            shared.update(current_p=100000, current_i=10000, ramp=4500)
            profiles["impedance"].update(stiffness=650, damping=60)
            # Every draft at its longest still fits in one request.
            for draft in values["formulas"].values():
                draft["text"] = "é" * 512
            for mode in schema["modes"]:
                values["mode"] = mode
                self.assertEqual(save(values), {"saved": True})
                self.assertEqual(json.loads(path.read_text()), values)
                self.assertEqual(json.loads(self.get("motor/settings")), values)
            for bad in (
                {"sustained": 201},
                {"peak": 7001},
                {"response": 0},
                {"observer": 0},
                {"ramp": 0},
                {"vp": 160},
                {"current_p": 0},
                {"current_i": -1},
                {"idle_current": -1},
            ):
                with self.assertRaises(urllib.error.HTTPError) as caught:
                    save(dict(values, shared=shared | bad))
                self.assertEqual(caught.exception.code, 400)
            for bad in (
                {"mode": True},
                {"action": "start"},
                {"modes": {}},
                {"mode": "bad"},
            ):
                with self.assertRaises(urllib.error.HTTPError):
                    save(values | bad)
            self.assertEqual(json.loads(self.get("motor/settings")), values)
            usb.assert_not_called()

    def test_hardware_and_evidence_are_offline(self):
        with (
            patch("robot.dashboard.hardware.CONFIG", self.viewer / "hardware.json"),
            patch.object(self.page.motor, "request") as usb,
            patch.object(self.page.controller, "prepare"),
        ):
            rig = motor_schema.load()["hardware"]
            rig["values"]["lower_mass_g"] += 15
            request = urllib.request.Request(
                self.url + "motor/hardware",
                json.dumps(
                    {
                        "action": "save",
                        **{k: rig[k] for k in ("id", "name", "kind", "version")},
                        "values": rig["values"],
                        "measured": ["lower_mass_g"],
                    }
                ).encode(),
                headers={"Content-Type": "application/json", "Origin": self.url[:-1]},
            )
            with (
                patch.object(self.page.motor, "port", object()),
                self.assertRaises(urllib.error.HTTPError) as error,
            ):
                urllib.request.urlopen(request, timeout=5)
            self.assertEqual(error.exception.code, 400)
            with urllib.request.urlopen(request, timeout=5) as result:
                changed = json.load(result)
            self.assertFalse(changed["matches"])
            status = json.loads(self.get("motor/controller"))
            self.assertEqual(status["version"], changed["version"])
            self.assertEqual(status["phase"], "preparing")
            evidence = json.loads(self.get("motor/evidence"))
            self.assertEqual(evidence["version"], changed["version"])
            self.assertEqual(evidence["estimates"], {})
            self.assertIn("Reconcile", evidence["next"])
            self.assertIn(b"workspace", self.get("motor-pendulum.js"))
            usb.assert_not_called()

    def test_fit_workspace_is_read_only_and_starts_from_installed_hardware(self):
        config = json.loads(self.get("motor/fitting/config"))
        self.assertIn(b"/motor-fitting.js", self.get("motor/fitting"))
        self.assertIn(b"/motor/fitting", self.get("motor/history"))
        self.assertIn(b"/motor/fitting", self.get("motor"))
        body = {
            "train": ["slow"],
            "test": [],
            "models": ["rigid"],
            "version": config["hardware"]["version"],
        }
        request = urllib.request.Request(
            self.url + "motor/fitting",
            json.dumps(body).encode(),
            headers={"Content-Type": "application/json", "Origin": self.url[:-1]},
        )
        with (
            patch.object(self.page.runs, "read", return_value={"runs": [arc("slow")]}),
            patch.object(self.page.controller, "request") as deployment,
            patch.object(self.page.motor, "request") as usb,
            urllib.request.urlopen(request, timeout=5) as response,
        ):
            results = json.load(response)["results"]
            self.assertAlmostEqual(results[0]["values"]["down_deg"], 37, delta=1)
            deployment.assert_not_called()
            usb.assert_not_called()
        self.assertEqual(self.post("motor/fitting", json.dumps(body).encode())[0], 403)

    def test_motor_fit_reads_saved_runs_without_usb(self):
        runs = {
            "probe": {
                "settings": {"mode": 4},
                "trace": probe(),
                "samples": [],
                "outcome": "Idle",
            },
            "forward": motion(1),
            "reverse": motion(-1),
            "sweep": {
                "settings": {"mode": 1, "goal": 10000},
                "samples": [asdict(s) for s in turns()],
                "outcome": "Idle",
            },
        }
        with (
            patch.object(
                self.page.runs, "read", side_effect=lambda k: {"runs": [runs[k]]}
            ),
            patch.object(self.page.motor, "request") as usb,
        ):
            up = json.loads(self.get("motor/fit?id=sweep&gravity=1"))
            self.assertAlmostEqual(up["Up from start · °"], 28, delta=2)
            fit = json.loads(self.get("motor/fit?id=probe"))
            self.assertAlmostEqual(fit["R effective · Ω"], 0.35, delta=0.02)
            fit = json.loads(self.get("motor/fit?id=forward&id=reverse"))
            self.assertAlmostEqual(fit["Acceleration · rad/s²/A"], 143, delta=2)
            with self.assertRaises(urllib.error.HTTPError) as caught:
                self.get("motor/fit?id=forward&id=forward")
            self.assertEqual(caught.exception.code, 400)
            usb.assert_not_called()

    def test_friction_validation_only_reads_saved_runs(self):
        log, runs = friction_fixture(motor_schema.load())
        query = "motor/friction?" + "&".join("id=" + k for k in runs)
        with (
            patch.object(self.page, "runs", log),
            patch.object(self.page.motor, "request") as usb,
        ):
            self.assertIn(b"Learn friction", self.get("motor/history"))
            self.assertIn(b"motor/friction?", self.get("motor-friction.js"))
            result = json.loads(self.get(query))
            self.assertEqual(len(result["runs"]), len(runs))
            self.assertIn("sliding", result["scores"])
            with self.assertRaises(urllib.error.HTTPError) as caught:
                self.get("motor/friction?id=1&id=1")
            self.assertEqual(caught.exception.code, 400)
            usb.assert_not_called()

    def test_force_panel_and_same_origin_session(self):
        self.assertIn(b'href="/motor/force"', self.get(""))
        self.assertIn(b'href="/motor/force"', self.get("motor"))
        self.assertIn(b"/force.js", self.get("motor/force"))
        self.assertIn(b"/motor-chart.js", self.get("force.js"))
        endpoint = "motor/force/session"
        with patch.object(
            self.page.force, "request", return_value={"scale": {}}
        ) as handler:
            self.assertEqual(self.post(endpoint, b"{}")[0], 403)
            handler.assert_not_called()
            request = urllib.request.Request(
                self.url + endpoint,
                b'{"action":"scale"}',
                headers={
                    "Origin": self.url.rstrip("/"),
                    "Content-Type": "application/json",
                },
            )
            with urllib.request.urlopen(request, timeout=5) as response:
                self.assertEqual(json.load(response), {"scale": {}})
            handler.assert_called_once_with({"action": "scale"})

    def test_motor_page_uses_a_momentary_control(self):
        html = self.get("motor")
        self.assertIn(b"Hold to run", html)
        self.assertIn(b'aria-keyshortcuts="Space"', html)
        self.assertNotIn(b'type="checkbox"', html)
        # The form is built from the schema, with each field's key.
        schema = json.loads(html.split(b'id="motor-schema">')[1].split(b"</script>")[0])
        self.assertEqual(schema["fields"]["duration"]["min"], 0)
        self.assertIsNone(schema["fields"]["duration"]["max"])
        self.assertEqual(schema["fields"]["peak"]["max"], 7000)

    def test_motor_references_point_to_unique_rows(self):
        html = self.get("motor")
        ids = re.findall(rb' id="([^"]+)"', html)
        self.assertEqual(len(ids), len(set(ids)))
        # Field rows are built by motor-form.js with the field's key as id.
        rows = {name.encode() for names in LAYOUT.values() for name in names}
        self.assertFalse(rows & set(ids), "A static id collides with a field")
        for anchor in re.findall(rb'href="#([^"]+)"', html):
            self.assertIn(anchor, set(ids) | rows)
        rules = html.split(b'<details id="guide">')[1].split(b"</footer>")[0]
        self.assertIn(b'href="#excess"', rules)
        self.assertIn(b'href="#peak"', rules)
        self.assertNotIn(b"250 mA", rules)

    def test_motor_percentages_keep_physical_inputs(self):
        html = self.get("motor")
        panel = html.split(b'<fieldset id="config">')[1].split(
            b'<div class="actions">'
        )[0]
        # What rarely changes stays folded away.
        shown, folded = panel.split(b'<details id="drive-settings">')
        for section in ("gains", "warnings", "limits"):
            self.assertIn(f'id="fields-{section}"'.encode(), folded)
            self.assertNotIn(f'id="fields-{section}"'.encode(), shown)
        # A formula is the only target, for every control type.
        for gone in (b'id="target"', b'id="slider"', b'id="fields-snaps"'):
            self.assertNotIn(gone, html)
        order = (
            "mode-buttons",
            "formula",
            "marks",
            "motion",
            "ladrc",
            "fields-ramp",
            "learn-editor",
            "drive-settings",
        )
        positions = [panel.index(f'id="{name}"'.encode()) for name in order]
        self.assertEqual(positions, sorted(positions))
        for section in LAYOUT:
            if not section.startswith("learn"):
                self.assertIn(f'id="fields-{section}"'.encode(), html)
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
        self.assertNotIn(b"motor-trace.js", self.get("motor.js"))
        self.assertIn(b"window.uPlot", self.get("motor-chart.js"))
        self.assertIn(b'id="spectrum-row"', html)
        self.assertRegex(html, rb'id="spectrum-max"[^>]*value="2\.5"')
        self.assertIn(b"motor-spectrum.js", self.get("motor-spectrum-plot.js"))
        self.assertIn(b"function spectrum", self.get("motor-spectrum.js"))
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
        for text in (b"TRACK_Q", b"TRACK_D", b"Q_RESPONSE", b"Warnings"):
            self.assertIn(text, html)
        reports = queue.Queue()
        reports.put(
            b"RUST1 40000 5 0 0 1616 0 -1443 -43 52 200 1563 6230 30000 128 0 0 160 180 0 0 0 0 0 1 12\n"
        )
        port = MagicMock()
        port.write.side_effect = len
        port.read_until.side_effect = lambda size: reports.get(timeout=3)
        port.close.side_effect = lambda: reports.put(b"")
        request = urllib.request.Request(
            self.url + "motor/session",
            json.dumps(
                {
                    "action": "connect",
                    "stream": True,
                    "revision": motor_schema.load()["revision"],
                }
            ).encode(),
            {"Origin": self.url[:-1], "Content-Type": "application/json"},
        )
        with (
            patch("robot.dashboard.motor.connect", return_value=(port, None, {})),
            urllib.request.urlopen(request, timeout=3) as stream,
        ):
            token = json.loads(stream.readline().removeprefix(b"data: "))["token"]
            stream.readline()
            event = json.loads(stream.readline().removeprefix(b"data: "))
            self.page.motor.close(token)
        sample = event["samples"][-1]
        keys = ("fault", "target", "q", "d", "speed", "bus", "warnings")
        self.assertEqual(
            tuple(sample[k] for k in keys), ("TRACK_D", 200, -43, 52, -1443, 1563, 128)
        )
        self.assertTrue(all(c.args[0] == b"READ\n" for c in port.write.call_args_list))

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
            self.assertNotIn(b'id="hold"', html)
            self.assertNotIn(b"/motor.js", html)
            self.assertIn(b"Download CSV", html)
            self.assertIn(b'id="spectrum-row"', html)
            self.assertRegex(html, rb'id="spectrum-max"[^>]*value="2\.5"')
            self.assertIn(b"motorChart", self.get("motor-history.js"))
            self.assertIn(b".trace", self.get("motor-chart.css"))
            self.assertEqual(json.loads(self.get("motor/runs"))["runs"], [])
            usb.assert_not_called()

    def test_motor_stream_and_commands_share_the_paired_usb_session(self):
        reports = queue.Queue()
        reports.put(REPORT.rstrip() + b" PATH\n")
        port = MagicMock()
        port.write.side_effect = len
        port.read_until.side_effect = lambda size: reports.get(timeout=3)
        port.close.side_effect = lambda: reports.put(b"")

        def send(action, **fields):
            request = urllib.request.Request(
                self.url + "motor/session",
                json.dumps({"action": action, "stream": True, **fields}).encode(),
                {"Origin": self.url[:-1], "Content-Type": "application/json"},
            )
            return urllib.request.urlopen(request, timeout=3)

        with (
            patch("robot.dashboard.motor.connect", return_value=(port, None, {})),
            send("connect", revision=motor_schema.load()["revision"]) as stream,
        ):

            def event():
                data = json.loads(stream.readline().removeprefix(b"data: "))
                self.assertEqual(stream.readline(), b"\n")
                return data

            token = event()["token"]
            idle = event()["samples"][-1]
            checked(self.page.motor, CONFIG, Sample(**idle))
            with send(
                "start",
                seq=1,
                token=token,
                tick=idle["tick"],
                settings=CONFIG,
                identity=self.page.motor.profile.identity,
            ) as reply:
                self.assertEqual(json.load(reply), {})
            self.assertTrue(
                any(
                    b" RUN RUST1 30000 " in c.args[0] for c in port.write.call_args_list
                )
            )
            reports.put(OFFSETS)
            ack = event()["samples"][-1]
            with send("keep", seq=2, token=token, tick=ack["tick"], run=ack["run"]):
                port.write.assert_any_call(b"KEEP 30400 30000\n")
            with send("stop", seq=3, token=token):
                port.write.assert_any_call(b"STOP\n")
            reports.put(
                REPORT.replace(b"30000 0 1", b"30800 0 1").replace(
                    b"5600 0 ", b"5600 30000 "
                )
            )
            self.assertEqual(event()["samples"][-1]["state"], "idle")
            reports.put(b"123 456 789 \n")
            reports.put(REPORT.replace(b"30000 0 1", b"31200 0 1"))
            self.assertIn("3 ms", event()["notice"])
            port.write.assert_any_call(b"TRACE 30000.0\n")
            with send("disconnect", seq=4, token=token):
                port.close.assert_called_once()
            self.assertEqual(event(), {"error": "Disconnected"})

        self.page.runs.pending.join()
        (summary,) = json.loads(self.get("motor/runs"))["runs"]
        self.assertNotIn("samples", summary)
        self.assertEqual(summary["settings"] | CONFIG, summary["settings"])
        self.assertEqual(summary["settings"]["formula"]["expression"], "0.25")
        (trace,) = json.loads(self.get("motor/observer/traces"))
        self.assertEqual((trace["id"], trace["count"]), (summary["id"], 3))
        self.assertEqual(summary["stop"]["reason"], "Dashboard")
        self.assertEqual(summary["outcome"], "Idle")
        body = self.get("motor/runs?id=" + summary["id"])
        self.assertNotIn(token.encode(), body)
        self.assertEqual(
            [s["state"] for s in json.loads(body)["runs"][0]["samples"]],
            ["offsets", "idle"],
        )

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

    def test_observer_lab_is_read_only(self):
        self.assertIn(b"/motor/observer", self.get("motor"))
        self.assertIn(b"/observer.js", self.get("motor/observer"))
        self.assertNotIn(b"/motor/session", self.get("observer.js"))
        self.assertEqual(json.loads(self.get("motor/observer/traces")), [])
        self.assertEqual(
            len(json.loads(self.get("motor/observer/benchmark"))["names"]), 5
        )
        with self.assertRaises(urllib.error.HTTPError) as error:
            self.get("motor/observer/benchmark?train=a&test=a")
        self.assertEqual(error.exception.code, 400)


if __name__ == "__main__":
    unittest.main()
