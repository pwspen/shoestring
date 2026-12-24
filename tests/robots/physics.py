from unittest.mock import patch

from robot.robots.arm import ROBOT, ArmSim


def cpu_featherstone(**options) -> ArmSim:
    # Long single-arm runs read joint state every millisecond. Keep it on
    # the controller's CPU to avoid synchronizing with CUDA at every step.
    with patch("robot.sim.wp.get_cuda_device_count", return_value=0):
        return ArmSim(ROBOT, solver="featherstone", **options)
