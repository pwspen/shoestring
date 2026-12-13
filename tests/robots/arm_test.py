# pyright: reportOptionalMemberAccess=false
import json
import math
import unittest

from robot.robots import arm
from robot.robots.arm import ArmSim

ROBOT, ARM = arm.ROBOT, arm.ARM
CENTRE = {f"{j.name}.pos": j.centre for j in ROBOT.joints}


def run(bus: ArmSim, seconds: float) -> dict[str, float]:
    for _ in range(int(seconds / 1e-3)):
        bus.step()
    return bus.positions()


class JointsTest(unittest.TestCase):
    def test_actuators_are_in_joint_space(self) -> None:
        joints = {joint.name: joint for joint in ROBOT.joints}
        lift = ARM.joints[ARM.index["shoulder_lift"]]
        motor = ARM.motors[lift.motor]
        self.assertAlmostEqual(
            joints["shoulder_lift"].actuator.peak, motor.peak * lift.ratio
        )
        self.assertIsNone(joints["shoulder_lift"].actuator.stiffness)  # a torque motor
        pitch = joints["wrist_flex"]
        self.assertIsNotNone(pitch.actuator.stiffness)  # behind a series spring
        self.assertAlmostEqual(pitch.to_units(math.radians(30)), 30.0)
        self.assertAlmostEqual(joints["gripper"].to_angle(100.0), ARM.jaw_open)
        self.assertIs(ROBOT.sim, ArmSim)
        self.assertIsNone(ROBOT.live)


class ArmSimTest(unittest.TestCase):
    def test_holds_centre_against_gravity(self) -> None:
        bus = ArmSim(ROBOT, targets=lambda t: CENTRE)
        positions = run(bus, 1.5)
        for key, value in CENTRE.items():
            self.assertAlmostEqual(positions[key], value, delta=0.5, msg=key)
        # The springs carry the arm, the motors only the small residual.
        self.assertLess(abs(bus.torque[ARM.index["shoulder_lift"]]), 1.0)
        self.assertLess(abs(bus.torque[ARM.index["elbow_flex"]]), 0.5)

    def test_payload_loads_the_lift_motor(self) -> None:
        bus = ArmSim(ROBOT, payload=1.0, targets=lambda t: CENTRE)
        run(bus, 1.5)
        load = bus.sync_read("Present_Load")
        self.assertEqual(set(load), set(bus.motors))
        self.assertGreater(load["shoulder_lift"], 100)  # > 10 % of peak
        self.assertEqual(bus.sync_read("Torque_Limit")["shoulder_lift"], 340)

    def test_series_joints_follow_through_the_spring(self) -> None:
        bus = ArmSim(ROBOT, targets=lambda t: CENTRE)
        goal = dict(CENTRE, **{"wrist_flex.pos": 40.0, "wrist_roll.pos": 30.0})
        bus.send(goal)
        positions = run(bus, 1.5)
        self.assertAlmostEqual(positions["wrist_flex.pos"], 40.0, delta=1.0)
        # Pitching winds the roll tendon; the hub's coupling term undoes it.
        self.assertAlmostEqual(positions["wrist_roll.pos"], 30.0, delta=1.0)
        pitch = ARM.index["wrist_flex"]
        self.assertGreater(math.degrees(bus.deflection[pitch]), 0.0)  # holding up

    def test_kamino_closes_the_rod_loop(self) -> None:
        bus = ArmSim(ROBOT, targets=lambda t: CENTRE, solver="kamino")
        # The crank, then a pin and a lug hinge per rod.
        self.assertEqual(len(bus.dof), len(ARM.joints) + 5)
        for _ in range(150):
            bus.step()
        q = bus.state.joint_q.numpy()
        lift, elbow = bus.dof["shoulder_lift"], bus.dof["elbow_flex"]
        # The crank stays parallel to the forearm: the loop holds, not a transfer.
        self.assertAlmostEqual(
            q[bus.dof["elbow_flex_crank"]], q[lift] - q[elbow], places=2
        )
        self.assertAlmostEqual(math.degrees(q[elbow]), 75.0, delta=1.0)
        self.assertGreater(bus.rod_force, 0.0)  # the rods pull the forearm up
        self.assertIn("rod/force", bus.scalars())

    def test_read_catches_up_with_the_clock(self) -> None:
        bus = ArmSim(ROBOT, targets=lambda t: CENTRE)
        positions, target = bus.read()
        self.assertEqual(target, CENTRE)
        self.assertEqual(set(positions), set(CENTRE))
        self.assertAlmostEqual(positions["gripper.pos"], 50.0, delta=0.1)
        # The supervisor sends snapshots as JSON: no numpy scalars allowed.
        json.dumps([positions, bus.sync_read("Present_Load")])


if __name__ == "__main__":
    unittest.main()
