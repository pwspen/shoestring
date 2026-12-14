import json
import socket
import tempfile
import unittest
from pathlib import Path

from robot.service import advertise, describe, run_api, running, state_file


class DescribeTest(unittest.TestCase):
    def test_stream_and_page(self) -> None:
        self.assertEqual(
            describe("127.0.0.1", 7802, 7803),
            {
                "address": "rerun+http://127.0.0.1:7803/proxy",
                "page": "http://127.0.0.1:7802/",
            },
        )

    def test_a_wildcard_bind_is_reached_on_localhost(self) -> None:
        self.assertEqual(describe("0.0.0.0", 1, 2)["page"], "http://127.0.0.1:1/")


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
