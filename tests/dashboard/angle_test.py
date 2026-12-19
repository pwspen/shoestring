import unittest
from types import SimpleNamespace
from unittest.mock import patch

from robot.dashboard import angle


class AngleTest(unittest.TestCase):
    def test_spi_sampling_window(self):
        window = b"GATE_OFF intervals=1000 us=50000 gap=51 read=11"
        for clock in (b"2625000", b"5250000"):
            for rate in (b"1000", b"5000", b"20000"):
                line = window + b" spi=" + clock + b" target=" + rate
                self.assertIsNotNone(
                    angle.REPORT.fullmatch(line + b" work=15 overruns=0\r\n")
                )
                self.assertIsNone(angle.REPORT.fullmatch(line + b"\n"))
        for suffix in (
            b"spi=4000000 target=20000 work=12 overruns=0",
            b"spi=5250000 target=0 work=9 overruns=0",
            b"spi=5250000 target=20000 work=0 overruns=0",
            b"spi=5250000 target=20000 work=9 overruns=-1",
        ):
            self.assertIsNone(angle.REPORT.fullmatch(window + b" " + suffix + b"\n"))
        self.assertIsNone(angle.REPORT.fullmatch(b"SPI 20000 5250\n"))

    def test_sampling_window(self):
        line = b"GATE_OFF intervals=1000 us=1000002 gap=1008 read=315\r\n"
        self.assertIsNotNone(angle.REPORT.fullmatch(line))
        for old, new in (
            (b"GATE_OFF ", b""),
            (b"intervals=1000", b"intervals=999"),
            (b"us=1000002", b"us=0"),
            (b"gap=1008", b"gap=-1"),
            (b"read=315", b"read=1e9"),
        ):
            self.assertIsNone(angle.REPORT.fullmatch(line.replace(old, new)))

    def test_csn_holds(self):
        for row in (
            b"GATE_OFF csn=HIGH remaining=5000 pin=1\r\n",
            b"GATE_OFF csn=LOW remaining=42 pin=0\n",
            b"GATE_OFF csn=LOW remaining=2600 pin=1\n",
        ):
            self.assertIsNotNone(angle.REPORT.fullmatch(row))
        for field in (
            b"remaining=0 pin=0",
            b"remaining=5001 pin=1",
            b"remaining=1 pin=2",
        ):
            self.assertIsNone(
                angle.REPORT.fullmatch(b"GATE_OFF csn=LOW " + field + b"\n")
            )

    def test_i2c_reports(self):
        for line in (
            b"GATE_OFF i2c=0x06 status=OK deg=172.01 good=22 invalid=0\r\n",
            b"GATE_OFF i2c=0x46 status=NO_ACK good=0 invalid=4\n",
        ):
            self.assertIsNotNone(angle.REPORT.fullmatch(line))
            self.assertIsNone(angle.REPORT.fullmatch(line.replace(b"GATE_OFF ", b"")))
            self.assertIsNone(angle.REPORT.fullmatch(line.replace(b"6 ", b"7 ")))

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
