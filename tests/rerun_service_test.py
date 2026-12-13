import json
import socket
import tempfile
import unittest
from pathlib import Path

from robot.rerun_service import describe, running, state_file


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
