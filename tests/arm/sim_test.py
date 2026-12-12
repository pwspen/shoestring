# pyright: reportOptionalMemberAccess=false
import json
import math
import unittest

from robot.arm import spec
from robot.arm.sim import SimBus, to_units

ARM = spec.load()
CENTRE = {f"{j.name}.pos": to_units(ARM, j, j.centre) for j in ARM.joints}


def run(bus: SimBus, seconds: float) -> dict[str, float]:
    for _ in range(int(seconds / 1e-3)):
        bus.step()
    return bus.positions()


class SimBusTest(unittest.TestCase):
    def test_holds_centre_against_gravity(self):
        bus = SimBus(ARM, targets=lambda t: CENTRE)
        positions = run(bus, 1.5)
        for key, value in CENTRE.items():
            self.assertAlmostEqual(positions[key], value, delta=0.5, msg=key)
        # The springs carry the arm, the motors only the small residual.
        self.assertLess(abs(bus.torque[ARM.index["shoulder_lift"]]), 1.0)
        self.assertLess(abs(bus.torque[ARM.index["elbow_flex"]]), 0.5)

    def test_payload_loads_the_lift_motor(self):
        bus = SimBus(ARM, payload=1.0, targets=lambda t: CENTRE)
        run(bus, 1.5)
        load = bus.sync_read("Present_Load")
        self.assertEqual(set(load), set(bus.motors))
        self.assertGreater(load["shoulder_lift"], 100)  # > 10 % of peak
        self.assertEqual(bus.sync_read("Torque_Limit")["shoulder_lift"], 340)

    def test_series_joints_follow_through_the_spring(self):
        bus = SimBus(ARM, targets=lambda t: CENTRE)
        goal = dict(CENTRE, **{"wrist_flex.pos": 40.0, "wrist_roll.pos": 30.0})
        bus.send(goal)
        positions = run(bus, 1.5)
        self.assertAlmostEqual(positions["wrist_flex.pos"], 40.0, delta=1.0)
        # Pitching winds the roll tendon; the hub's coupling term undoes it.
        self.assertAlmostEqual(positions["wrist_roll.pos"], 30.0, delta=1.0)
        pitch = ARM.index["wrist_flex"]
        self.assertGreater(math.degrees(bus.deflection[pitch]), 0.0)  # holding up

    def test_kamino_closes_the_rod_loop(self):
        bus = SimBus(ARM, targets=lambda t: CENTRE, solver="kamino")
        self.assertEqual(len(bus.dof), len(ARM.joints) + 3)
        for _ in range(150):
            bus.step()
        q = bus.state.joint_q.numpy()
        lift, elbow = bus.dof["shoulder_lift"], bus.dof["elbow_flex"]
        # The crank stays parallel to the forearm: the loop holds, not a transfer.
        self.assertAlmostEqual(
            q[bus.dof["elbow_flex_crank"]], q[lift] - q[elbow], places=2
        )
        self.assertAlmostEqual(math.degrees(q[elbow]), 75.0, delta=1.0)
        self.assertGreater(bus.rod_force, 0.0)  # the rod pulls the forearm up

    def test_read_catches_up_with_the_clock(self):
        bus = SimBus(ARM, targets=lambda t: CENTRE)
        positions, target = bus.read()
        self.assertEqual(target, CENTRE)
        self.assertEqual(set(positions), set(CENTRE))
        self.assertAlmostEqual(positions["gripper.pos"], 50.0, delta=0.1)
        # The supervisor sends snapshots as JSON: no numpy scalars allowed.
        json.dumps([positions, bus.sync_read("Present_Load")])
