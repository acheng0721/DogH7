"""Exercise the PC command tool on a Linux pseudo terminal, without a board."""
import os
from pathlib import Path
import pty
import select
import subprocess
import sys
import time
import tty
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from usb_motor import validate


class UsbMotorToolTest(unittest.TestCase):
    def test_validation(self):
        for command in ("AL30V0.3BL30V0.3CL30V0.3E", "LA30VA0.3LB30VB0.3LC30VC0.3E"):
            self.assertEqual(validate(command), command)
        for command in ("AL0V0.3BL0V0.3CL0V0.3E", "AL90V1BL90V3CL-35V3E", "LA0B90C35E", "LA90B0C-35E", "VA-1B3C3E", "VA1B-3C-3E", "SE", "QE", "VA+.3B-.3C-.3E"):
            self.assertEqual(validate(command), command)
        for command in ("AL91V1BL0V1CL0V1E", "AL0V0BL0V1CL0V1E",
                        "AL0V0.3BL0V0.3CL0V0E", "AL0V1BL90V3CL-35.1V3E",
                        "AL0V1.1BL0V1CL0V1E", "AL0V.3BL0V.3E",
                        "LA91B0C0E", "LA-0.1B0C0E", "LA0B90.1C0E", "VA1.1B0C0E", "VAnanB0E", "LA1B2", "VA1e-2B0E",
                        "LA0B0C35.1E", "LA0B0C-35.1E", "VA0B0C3.1E", "VA0B0C-3.1E",
                        "LA1B2E", "VA0B0E", "LA1B2CnanE"):
            with self.assertRaises(ValueError):
                validate(command)

    def test_new_protocol_requires_complete_ordered_axes(self):
        for command in ("AL1V.3BL2V.3E", "AL1V.3CL2V.3BL3V.3E",
                        "AL1V.3BL2V.3CL3E", "AL1VA.3BL2V.3CL3V.3E",
                        "AL1V.3LB2VB.3CL3V.3E", "AL1V.3BL2V.3CL3V.3xE"):
            with self.assertRaises(ValueError):
                validate(command)

    def run_tool(self, command, rate=None):
        master, slave = pty.openpty()
        tty.setraw(slave)
        port = os.ttyname(slave)
        arguments = [
            sys.executable, "-B", str(ROOT / "tools/usb_motor.py"), "--device", port,
            "--command", command, "--seconds", "0.16",
        ]
        if rate is not None:
            arguments.extend(["--rate",str(rate)])
        process = subprocess.Popen(arguments, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        captured = bytearray()
        deadline = time.monotonic() + 5
        try:
            while time.monotonic() < deadline:
                if select.select([master], [], [], .02)[0]:
                    data = os.read(master, 4096)
                    captured.extend(data)
                    # Only send a response after the command tool has set raw mode.
                    if b"E" in data:
                        for label, motor_id in (("A",1),("B",2),("C",3)):
                            os.write(master, f"[1000 ms] {label}(id={motor_id}) angle=+5.00 deg | speed=+0.000 rad/s | torque_motor=+0.000 Nm | temp=25 C | enabled=ON | status=0x0001 | faults=NONE | age=0 ms\r\n".encode())
                if process.poll() is not None:
                    # Collect the final SE, written by the tool's finally block.
                    while select.select([master], [], [], .02)[0]:
                        captured.extend(os.read(master, 4096))
                    break
            stdout, stderr = process.communicate(timeout=1)
            self.assertEqual(process.returncode, 0, stderr.decode())
            self.assertIn(b"A(id=1) angle=+5.00 deg", stdout)
            self.assertIn(b"B(id=2) angle=+5.00 deg", stdout)
            self.assertIn(b"C(id=3) angle=+5.00 deg", stdout)
            return bytes(captured)
        finally:
            if process.poll() is None:
                process.kill()
                process.communicate()
            os.close(slave)
            os.close(master)

    def test_query_and_position_sent_once(self):
        self.assertEqual(self.run_tool("QE"), b"QE")
        self.assertEqual(self.run_tool("LA5B5C5E"), b"LA5B5C5E")
        command="AL0V0.3BL0V0.3CL0V0.3E"
        self.assertEqual(self.run_tool(command), command.encode())

    def test_velocity_sent_once_and_finishes_with_stop(self):
        self.assertEqual(self.run_tool("VA0.3B0.3C0.3E"), b"VA0.3B0.3C0.3ESE")

    def test_optional_velocity_repeat_finishes_with_stop(self):
        sent = self.run_tool("VA0.3B0.3C0.3E", rate=20)
        self.assertGreaterEqual(sent.count(b"VA0.3B0.3C0.3E"), 2)
        self.assertTrue(sent.endswith(b"SE"), sent)


if __name__ == "__main__":
    unittest.main()
