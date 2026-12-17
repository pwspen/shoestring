import json
import socket
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from robot.service import (
    advertise,
    describe,
    run_api,
    running,
    state_file,
    tailnet_name,
)


class DescribeTest(unittest.TestCase):
    def test_stream_and_page(self) -> None:
        self.assertEqual(
            describe("127.0.0.1", 7802, 7803),
            {
                "address": "rerun+http://127.0.0.1:7803/proxy",
                "page": "http://127.0.0.1:7802/dashboard",
            },
        )

    def test_a_wildcard_bind_is_reached_on_localhost(self) -> None:
        self.assertEqual(
            describe("0.0.0.0", 1, 2)["page"], "http://127.0.0.1:1/dashboard"
        )

    def test_the_page_is_on_the_tailnet_once_published(self) -> None:
        service = describe("127.0.0.1", 7802, 7803, "brain.tail1.ts.net")
        self.assertEqual(service["page"], "https://brain.tail1.ts.net:7802/dashboard")
        self.assertEqual(service["address"], "rerun+http://127.0.0.1:7803/proxy")


class TailnetNameTest(unittest.TestCase):
    def test_from_tailscale_status(self) -> None:
        done = subprocess.CompletedProcess(
            [], 0, b'{"Self": {"DNSName": "brain.tail1.ts.net."}}'
        )
        with mock.patch("subprocess.run", return_value=done):
            self.assertEqual(tailnet_name(), "brain.tail1.ts.net")

    def test_none_without_tailscale(self) -> None:
        with mock.patch("subprocess.run", side_effect=FileNotFoundError):
            self.assertIsNone(tailnet_name())


class StateFileTest(unittest.TestCase):
    def setUp(self) -> None:
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)
        self.path = Path(self.dir.name) / "rerun.json"

    def test_found_while_its_port_answers(self) -> None:
        with socket.create_server(("127.0.0.1", 0)) as server:
            service = describe("127.0.0.1", 1, server.getsockname()[1])
            with advertise(self.path, service):
                self.assertEqual(running(self.path), service)
        self.assertFalse(self.path.exists())

    def test_a_stale_file_is_ignored(self) -> None:
        with socket.create_server(("127.0.0.1", 0)) as server:
            port = server.getsockname()[1]
        self.path.write_text(json.dumps(describe("127.0.0.1", 1, port)))
        self.assertIsNone(running(self.path))

    def test_no_or_broken_file_is_none(self) -> None:
        self.assertIsNone(running(self.path))
        self.path.write_text("{")
        self.assertIsNone(running(self.path))
        self.assertIsNone(run_api(self.path))

    def test_run_api(self) -> None:
        with socket.create_server(("127.0.0.1", 0)) as server:
            api = f"http://127.0.0.1:{server.getsockname()[1]}/"
            with advertise(self.path, {"api": api}):
                self.assertEqual(run_api(self.path), api)

    def test_a_file_taken_over_is_left_alone(self) -> None:
        with advertise(self.path, {"api": "a"}):
            self.path.write_text(json.dumps({"api": "b"}))
        self.assertTrue(self.path.exists())

    def test_state_file_follows_xdg(self) -> None:
        self.assertEqual(
            state_file("run", {"XDG_STATE_HOME": "/s"}), Path("/s/robot/run.json")
        )


if __name__ == "__main__":
    unittest.main()
