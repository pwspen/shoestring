import unittest
from types import SimpleNamespace
from unittest.mock import patch

from robot.dashboard import angle


class AngleTest(unittest.TestCase):
    def test_only_open_single_stm32_port(self):
        def usb(ids, device="test"):
            return SimpleNamespace(vid=ids[0], pid=ids[1], device=device)

        stm = usb(angle.STM32_CDC)
        other = usb((0x1A86, 0x55D3), "other")
        with (
            patch.object(angle.list_ports, "comports") as ports,
            patch.object(angle.serial, "Serial") as open_port,
        ):
            for devices, reason in [
                ([other], "No XDrive"),
                ([usb(angle.DFU)], "DFU"),
                ([usb(angle.ODRIVE)], "ODrive"),
                ([stm, usb(angle.STM32_CDC, "second")], "Several"),
            ]:
                ports.return_value = devices
                with self.assertRaisesRegex(ValueError, reason):
                    angle.connect()
            open_port.assert_not_called()
            ports.return_value = [other, stm]
            angle.connect()
            open_port.assert_called_once_with(
                "test", 115200, timeout=0.5, exclusive=True
            )
