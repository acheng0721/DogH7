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
from usb_motor import AXES, MAX_COMMAND_LENGTH, POSITION_LIMITS, validate

POSITION_PD = "AL-20BL-20CL-20DL-20EL-20FL-20aL-20bL-20cL-20dL-20eL-20fL-20Z"
POSITION_SPEED = (
    "AL-20V0.3BL-20V0.3CL-20V0.3DL-20V0.3EL-20V0.3FL-20V0.3"
    "aL-20V0.3bL-20V0.3cL-20V0.3dL-20V0.3eL-20V0.3fL-20V0.3Z"
)
VELOCITY = "VA0.3B0.3C0.3D0.3E0.3F0.3a0.3b0.3c0.3d0.3e0.3f0.3Z"


def position_pd(angles):
    return "".join(f"{axis}L{angle}" for axis, angle in zip(AXES, angles)) + "Z"


def position_speed(angles, speeds=(.3,) * 12):
    return "".join(f"{axis}L{angle}V{speed}" for axis, angle, speed in zip(AXES, angles, speeds)) + "Z"


class UsbMotorToolTest(unittest.TestCase):
    def test_validation(self):
        for command in (POSITION_PD, POSITION_SPEED, position_pd([0] * 12),
                        position_pd([-25, -90, -90, 65, 0, 90] * 2),
                        position_speed([-25, -90, -90, 65, 0, 90] * 2, [1, 3, 3, 1, 3, 3] * 2),
                        "VA-1B3C3D1E-3F-3a1b-3c3d-1e3f-3Z",
                        "VA0B0C0D0E0F0a0b0c0d0e0f0Z", "SZ", "QZ",
                        "LZ", "LCZ", "LDZ", "LDAZ", "LDdZ"):
            self.assertEqual(validate(command), command)
        for axis in range(12):
            low, high = POSITION_LIMITS[axis]
            for invalid_angle in (low - .1, high + .1):
                angles = [0] * 12
                angles[axis] = invalid_angle
                with self.assertRaises(ValueError):
                    validate(position_pd(angles))
                with self.assertRaises(ValueError):
                    validate(position_speed(angles))
            limit = 1 if axis % 3 == 0 else 3
            for invalid_speed in (0, -.3, limit + .1):
                speeds = [.3] * 12
                speeds[axis] = invalid_speed
                with self.assertRaises(ValueError):
                    validate(position_speed([0] * 12, speeds))
            for invalid_speed in (-limit - .1, limit + .1):
                speeds = [0] * 12
                speeds[axis] = invalid_speed
                command = "V" + "".join(f"{a}{v}" for a, v in zip(AXES, speeds)) + "Z"
                with self.assertRaises(ValueError):
                    validate(command)
        for command in (POSITION_PD.replace("AL-20", "ALnan", 1),
                        POSITION_PD.replace("AL-20", "AL1e-2", 1),
                        POSITION_PD.replace("AL-20", "ALinf", 1),
                        "AL-20BL-20CL-20DL-20EL-20FL-20Z",
                        "AL-20V0.3BL-20V0.3CL-20V0.3DL-20V0.3EL-20V0.3FL-20V0.3Z",
                        "AL-20BL-20CL-20E", "LA-20B-20C-20E", "SE", "QE"):
            with self.assertRaises(ValueError):
                validate(command)

    def test_new_protocol_requires_complete_ordered_axes(self):
        for command in (POSITION_PD[:POSITION_PD.index("fL")] + "Z",
                        POSITION_PD.replace("dL", "aL"),
                        POSITION_PD.replace("dL-20eL-20", "eL-20dL-20"),
                        POSITION_PD.replace("cL-20", "cL-20V0.3"),
                        POSITION_SPEED.replace("cL-20V0.3", "cL-20"),
                        POSITION_PD.replace("AL-20", "LA-20"),
                        POSITION_PD[:-1] + "E", POSITION_PD[:-1], POSITION_PD + "x",
                        "VA0B0C0D0E0F0Z", "VA0B0C0D0E0F0a0b0c0d0f0e0Z"):
            with self.assertRaises(ValueError):
                validate(command)

    def test_frame_length(self):
        command = POSITION_SPEED.replace("AL-20", "AL-" + "0" * (MAX_COMMAND_LENGTH - len(POSITION_SPEED)) + "20", 1)
        self.assertEqual(len(command), MAX_COMMAND_LENGTH)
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
            arguments.extend(["--rate", str(rate)])
        process = subprocess.Popen(arguments, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        captured = bytearray()
        deadline = time.monotonic() + 5
        try:
            while time.monotonic() < deadline:
                if select.select([master], [], [], .02)[0]:
                    data = os.read(master, 4096)
                    captured.extend(data)
                    if b"Z" in data:
                        for motor_id, label in enumerate(AXES, start=1):
                            os.write(master, f"[1000 ms] {label}(id={motor_id}) angle=+5.00 deg | speed=+0.000 rad/s | torque_motor=+0.000 Nm | temp=25 C | enabled=ON | status=0x0001 | faults=NONE | age=0 ms\r\n".encode())
                    if bytes(captured) == b"ZEROf\n":
                        os.write(master, b"OK ZERO f FLASH\r\n")
                if process.poll() is not None:
                    while select.select([master], [], [], .02)[0]:
                        captured.extend(os.read(master, 4096))
                    break
            stdout, stderr = process.communicate(timeout=1)
            self.assertEqual(process.returncode, 0, stderr.decode())
            for motor_id, label in enumerate(AXES, start=1):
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
        self.assertEqual(self.run_tool(POSITION_PD), POSITION_PD.encode())
        self.assertEqual(self.run_tool(POSITION_SPEED), POSITION_SPEED.encode())

    def test_drive_zero_sent_once(self):
        for axis in AXES:
            self.assertEqual(validate("ZERO" + axis), "ZERO" + axis)
        self.assertEqual(self.run_tool("ZEROf"), b"ZEROf\n")

    def test_velocity_sent_once_and_finishes_with_stop(self):
        self.assertEqual(self.run_tool(VELOCITY), (VELOCITY + "SZ").encode())

    def test_optional_velocity_repeat_finishes_with_stop(self):
        sent = self.run_tool(VELOCITY, rate=20)
        self.assertGreaterEqual(sent.count(VELOCITY.encode()), 2)
        self.assertTrue(sent.endswith(b"SZ"), sent)


if __name__ == "__main__":
    unittest.main()
