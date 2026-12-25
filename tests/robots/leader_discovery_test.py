import contextlib
import io
import json
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from robot import main
from robot.robots import leader, so100


class LeaderDiscoveryTest(unittest.TestCase):
    def setUp(self):
        self.config = (
            Path(self.enterContext(tempfile.TemporaryDirectory())) / "ports.json"
        )
        self.enterContext(mock.patch.object(so100, "CONFIG", self.config))
        self.ports = self.enterContext(mock.patch.object(so100, "usb_ports"))
        self.prompt = self.enterContext(mock.patch.object(so100, "wait_for"))
        self.enterContext(contextlib.redirect_stdout(io.StringIO()))

    def test_only_leader_no_setup_or_dashboard(self):
        self.ports.side_effect = [{"a": "/dev/old"}, {}, {"a": "/dev/new"}]
        with mock.patch.object(main, "sim") as simulate:
            main.run("sim", ["--no-dashboard"])
        self.assertEqual(simulate.call_args.args[0].leader_port, "/dev/new")
        self.assertEqual(json.loads(self.config.read_text()), {"sim_leader": "a"})
        unplug, reconnect = self.prompt.call_args_list
        self.assertIn("Unplug", unplug.args[0])
        self.assertIn("back in", reconnect.args[0])

    def test_dashboard_discovers_saved_follower_and_rechecks_serial_on_restart(self):
        pair = {"leader": "a", "follower": "b"}
        self.config.write_text(json.dumps(pair))
        other = {"bench": "/dev/bench"}
        self.ports.side_effect = [
            other | {"b": "/dev/old"},
            other,
            other | {"b": "/dev/new"},
            {"a": "/dev/old", "b": "/dev/restarted"},
        ]
        with (
            mock.patch.object(main, "Supervisor") as supervisor,
            mock.patch.object(main.manual, "terminal"),
        ):
            main.run("sim", [])
        supervisor.return_value.run.assert_called_once()
        self.assertEqual(
            json.loads(self.config.read_text()), pair | {"sim_leader": "b"}
        )
        command = supervisor.call_args.args[0]
        with mock.patch.object(main, "sim") as simulate:
            main.run("sim", command[command.index("sim") + 1 :])
        args = simulate.call_args.args[0]
        self.assertTrue(args.supervised)
        self.assertEqual(leader.leader_port(args.leader_port), "/dev/restarted")
        self.assertEqual(self.prompt.call_count, 2)

    def test_ambiguous_or_wrong_device_leaves_assignments_alone(self):
        before = {"b": "/dev/1", "c": "/dev/2"}
        remaining = {"c": "/dev/2"}
        saved = json.dumps({"sim_leader": "a"})
        self.config.write_text(saved)
        for changes in (
            [before],
            [{}],
            [remaining, remaining],
            [remaining, remaining | {"d": "/dev/1"}],
            [remaining, before | {"d": "/dev/3"}],
        ):
            self.ports.side_effect = [before, *changes]
            with (
                self.subTest(changes=changes),
                self.assertRaisesRegex(SystemExit, "retry"),
            ):
                main.run("sim", [])
            self.assertEqual(self.config.read_text(), saved)

    def test_no_discovery_when_usb_is_unneeded_or_already_specified(self):
        with mock.patch.object(main, "sim"):
            for flags in (
                ["--leader-port", "/dev/1"],
                ["--no-leader"],
                ["--replay-leader", "run.jsonl"],
            ):
                main.run("sim", ["--no-dashboard", *flags])
        self.ports.assert_not_called()
        self.prompt.assert_not_called()

    def test_cancelled_discovery_does_not_save_the_only_device(self):
        self.ports.return_value = {"a": "/dev/1"}
        self.prompt.side_effect = EOFError
        with self.assertRaisesRegex(SystemExit, "cancelled"):
            main.run("sim", [])
        self.assertFalse(self.config.exists())

    def test_device_path_is_not_saved_as_a_serial(self):
        port = {"/dev/1": "/dev/1"}
        self.ports.side_effect = [port, {}, port]
        with self.assertRaisesRegex(SystemExit, "--leader-port /dev/1"):
            main.run("sim", [])
        self.assertFalse(self.config.exists())

    def test_pair_setup_after_sim_only_discovery_keeps_sim_leader(self):
        self.config.write_text(json.dumps({"sim_leader": "c"}))
        pair = {"a": "/dev/1", "b": "/dev/2"}
        self.ports.side_effect = [pair, {"b": "/dev/2"}, pair]
        self.assertEqual(so100.resolve_ports(), ("/dev/2", "/dev/1"))
        self.assertEqual(
            json.loads(self.config.read_text()),
            {"leader": "a", "follower": "b", "sim_leader": "c"},
        )
