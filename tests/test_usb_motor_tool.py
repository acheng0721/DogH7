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

POSITION = "AL30V0.3BL30V0.3CL30V0.3DL30V0.3EL30V0.3FL30V0.3Z"
VELOCITY = "VA0.3B0.3C0.3D0.3E0.3F0.3Z"


def position(angles, speeds=(.3,) * 6):
    return "".join(f"{axis}L{angle}V{speed}" for axis, angle, speed in
                   zip("ABCDEF", angles, speeds)) + "Z"


class UsbMotorToolTest(unittest.TestCase):
    def test_validation(self):
        for command in (POSITION, position([0] * 6),
                        position([85, 90, -35, 90, 90, 35], [1, 3, 3, 1, 3, 3]),
                        position([0, 0, 35, 0, 0, -35]),
                        "VA-1B3C3D1E-3F-3Z", "VA+.3B-.3C-.3D+.3E-.3F-.3Z",
                        "VA0B0C0D0E0F0Z", "SZ", "QZ"):
            self.assertEqual(validate(command), command)
        for axis in range(6):
            low, high = ((0, 85), (0, 90), (-35, 35), (0, 90), (0, 90), (-35, 35))[axis]
            for invalid_angle in (low - .1, high + .1):
                angles = [0] * 6
                angles[axis] = invalid_angle
                with self.assertRaises(ValueError):
                    validate(position(angles))
            limit = 1 if axis % 3 == 0 else 3
            for invalid_speed in (0, -.3, limit + .1):
                speeds = [.3] * 6
                speeds[axis] = invalid_speed
                with self.assertRaises(ValueError):
                    validate(position([0] * 6, speeds))
            for invalid_speed in (-limit - .1, limit + .1):
                speeds = [0] * 6
                speeds[axis] = invalid_speed
                command = "V" + "".join(f"{a}{v}" for a, v in zip("ABCDEF", speeds)) + "Z"
                with self.assertRaises(ValueError):
                    validate(command)
        for command in (POSITION.replace("V0.3", "Vnan", 1),
                        POSITION.replace("V0.3", "V1e-2", 1),
                        POSITION.replace("V0.3", "Vinf", 1),
                        "AL30V0.3BL30V0.3CL30V0.3E", "LA30B30C30E", "SE", "QE"):
            with self.assertRaises(ValueError):
                validate(command)

    def test_new_protocol_requires_complete_ordered_axes(self):
        for command in (POSITION[:POSITION.index("FL")]+"Z",
                        POSITION.replace("DL", "AL"),
                        POSITION.replace("DL30V0.3EL30V0.3", "EL30V0.3DL30V0.3"),
                        POSITION.replace("CL30V0.3", "CL30"),
                        POSITION.replace("AL30V0.3", "LA30VA0.3"),
                        POSITION[:-1]+"E", POSITION[:-1], POSITION+"x",
                        "VA0B0C0D0E0Z", "VA0B0C0D0F0E0Z"):
            with self.assertRaises(ValueError):
                validate(command)

    def test_frame_length(self):
        # Redundant leading zeros retain a valid finite value across USB packets.
        command = POSITION.replace("AL30", "AL" + "0" * (256-len(POSITION)) + "30", 1)
        self.assertEqual(len(command), 256)
        self.assertEqual(validate(command), command)
        with self.assertRaises(ValueError):
            validate(command.replace("AL", "AL0", 1))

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
                    if b"Z" in data:
                        for motor_id, label in enumerate("ABCDEF", start=1):
                            os.write(master, f"[1000 ms] {label}(id={motor_id}) angle=+5.00 deg | speed=+0.000 rad/s | torque_motor=+0.000 Nm | temp=25 C | enabled=ON | status=0x0001 | faults=NONE | age=0 ms\r\n".encode())
                    if bytes(captured) == b"ZEROF\n":
                        os.write(master, b"OK ZERO F FLASH\r\n")
                if process.poll() is not None:
                    # Collect the final SZ, written by the tool's finally block.
                    while select.select([master], [], [], .02)[0]:
                        captured.extend(os.read(master, 4096))
                    break
            stdout, stderr = process.communicate(timeout=1)
            self.assertEqual(process.returncode, 0, stderr.decode())
            for motor_id, label in enumerate("ABCDEF", start=1):
                self.assertIn(f"{label}(id={motor_id}) angle=+5.00 deg".encode(), stdout)
            return bytes(captured)
        finally:
            if process.poll() is None:
                process.kill()
                process.communicate()
            os.close(slave)
            os.close(master)

    def test_query_and_position_sent_once(self):
        self.assertEqual(self.run_tool("QZ"), b"QZ")
        self.assertEqual(self.run_tool("SZ"), b"SZ")
        self.assertEqual(self.run_tool(POSITION), POSITION.encode())
        command = position([85, 90, -35, 90, 90, -35], [.333333] * 6)
        self.assertGreater(len(command), 64)
        self.assertEqual(self.run_tool(command), command.encode())

    def test_drive_zero_sent_once(self):
        for axis in "ABCDEF":
            self.assertEqual(validate("ZERO" + axis), "ZERO" + axis)
        self.assertEqual(self.run_tool("ZEROF"), b"ZEROF\n")

    def test_velocity_sent_once_and_finishes_with_stop(self):
        self.assertEqual(self.run_tool(VELOCITY), (VELOCITY+"SZ").encode())

    def test_optional_velocity_repeat_finishes_with_stop(self):
        sent = self.run_tool(VELOCITY, rate=20)
        self.assertGreaterEqual(sent.count(VELOCITY.encode()), 2)
        self.assertTrue(sent.endswith(b"SZ"), sent)


if __name__ == "__main__":
    unittest.main()
