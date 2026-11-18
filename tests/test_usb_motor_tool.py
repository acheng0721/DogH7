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
        for command in ("LA0VA0.3LB0VB0.3LC0VC0.3E", "LA90VA1LB90VB3LC-35VC3E", "LA0B90C35E", "LA90B0C-35E", "VA-1B3C3E", "VA1B-3C-3E", "SE", "QE", "VA+.3B-.3C-.3E"):
            self.assertEqual(validate(command), command)
        for command in ("LA91VA1LB0VB1LC0VC1E", "LA0VA0LB0VB1LC0VC1E",
                        "LA0VA0.3LB0VB0.3LC0VC0E", "LA0VA1LB90VB3LC-35.1VC3E",
                        "LA0VA1.1LB0VB1LC0VC1E", "LA0VA.3LB0VB.3E",
                        "LA91B0C0E", "LA-0.1B0C0E", "LA0B90.1C0E", "VA1.1B0C0E", "VAnanB0E", "LA1B2", "VA1e-2B0E",
                        "LA0B0C35.1E", "LA0B0C-35.1E", "VA0B0C3.1E", "VA0B0C-3.1E",
                        "LA1B2E", "VA0B0E", "LA1B2CnanE"):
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
        command="LA0VA0.3LB0VB0.3LC0VC0.3E"
        self.assertEqual(self.run_tool(command), command.encode())

    def test_velocity_sent_once_and_finishes_with_stop(self):
        self.assertEqual(self.run_tool("VA0.3B0.3C0.3E"), b"VA0.3B0.3C0.3ESE")

    def test_optional_velocity_repeat_finishes_with_stop(self):
        sent = self.run_tool("VA0.3B0.3C0.3E", rate=20)
        self.assertGreaterEqual(sent.count(b"VA0.3B0.3C0.3E"), 2)
        self.assertTrue(sent.endswith(b"SE"), sent)


if __name__ == "__main__":
    unittest.main()
