"""Calibration PC client must verify the firmware before any control command."""
from pathlib import Path
import os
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

REPORT = (b"[100 ms] A(id=1) angle=+30.00 deg | speed=+0.000 rad/s"
          b" | torque_motor=+0.500 Nm | temp=25 C | enabled=ON"
          b" | status=0x0001 | faults=NONE | age=0 ms\r\n")


class CalibrationClientTest(unittest.TestCase):
    def test_single_axis_validation(self):
        for command in ("AL0V.03Z", "AL90V1Z", "VA-1Z", "VA0Z", "OAZ", "ZEROA", "SZ", "QZ",
                        "HAT1V0.03D60M2Z", "HAT0.80V0.10D7M1.20Z", "HAT0.90V0.30D7M1.20Z"):
            self.assertEqual(validate(command, single_axis=True), command)
        for command in ("AL-1V.03Z", "AL90.1V.03Z", "AL0V0Z", "VA1.1Z", "OBZ", "ZEROB",
                        "AL0V.3BL0V.3CL0V.3DL0V.3EL0V.3FL0V.3Z",
                        "HAT0V.03D10M2Z", "HAT1V.03D10M1Z", "HAT1V.301D10M2Z",
                        "HAT1V.03D5M2Z", "HAT1V.03D91M2Z", "HATnanV.03D10M2Z", "HAT1V.03D10Z"):
            with self.assertRaises(ValueError):
                validate(command, single_axis=True)
        for command in ("AL0V.03Z", "VA-1Z", "OAZ", "HAT1V.03D10M2Z"):
            with self.assertRaises(ValueError):
                validate(command)

    def run_client(self, command, correct_profile=True, complete_home=False):
        master, slave = pty.openpty()
        tty.setraw(slave)
        p = subprocess.Popen([
            sys.executable, "-B", str(ROOT / "tools/motor1_control.py"),
            "--device", os.ttyname(slave), "--command", command, "--seconds", ".15",
        ], stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        captured = bytearray()
        pending = bytearray()
        frames = []
        try:
            deadline = time.monotonic() + 6
            while p.poll() is None and time.monotonic() < deadline:
                if select.select([master], [], [], .02)[0]:
                    data = os.read(master, 4096)
                    captured.extend(data)
                    pending.extend(data)
                    while b"Z" in pending:
                        frame, _, pending = pending.partition(b"Z")
                        frames.append(bytes(frame)+b"Z")
                        if len(frames)==1:
                            self.assertEqual(frames[0], b"QZ")
                        response = REPORT
                        if correct_profile:
                            response = b"MODE MOTOR1_CALIBRATION\r\n"+response
                        if frame.startswith(b"HAT"):
                            if complete_home:
                                # Queued status from a previous run must not cancel this run.
                                response += b"HOME A FAILED | reason=CANCELLED\r\n"
                            response += b"OK HOME A START\r\n"
                            if complete_home:
                                response += b"OK HOME A DONE ZERO_UNCHANGED\r\n"
                        os.write(master, response)
            out, err = p.communicate(timeout=1)
            while select.select([master], [], [], .01)[0]:
                captured.extend(os.read(master,4096))
            return p.returncode, bytes(captured), out.decode(), err.decode()
        finally:
            if p.poll() is None:
                p.kill(); p.communicate()
            os.close(slave);os.close(master)

    def test_position_and_manual_zero_after_profile_handshake(self):
        for command in ("AL20V.03Z", "OAZ", "SZ"):
            code, sent, out, err = self.run_client(command)
            self.assertEqual(code, 0, err)
            self.assertEqual(sent, b"QZ"+command.encode())
            self.assertIn("A(id=1)", out)

    def test_velocity_finishes_with_stop(self):
        code, sent, out, err = self.run_client("VA-.03Z")
        self.assertEqual(code, 0, err)
        self.assertEqual(sent, b"QZVA-.03ZSZ")

    def test_wrong_firmware_receives_only_query(self):
        code, sent, out, err = self.run_client("VA-.03Z", correct_profile=False)
        self.assertEqual(code, 1)
        self.assertEqual(sent, b"QZ")
        self.assertIn("未确认 Motor1Calibration", err)

    def test_homing_waits_for_done_and_does_not_stop_after_success(self):
        command="HAT1V.03D10M2Z"
        code, sent, out, err=self.run_client(command, complete_home=True)
        self.assertEqual(code,0,err)
        self.assertEqual(sent,b"QZ"+command.encode())
        self.assertIn("DONE ZERO_UNCHANGED",out)

    def test_unfinished_homing_times_out_and_cancels(self):
        command="HAT1V.03D10M2Z"
        code, sent, out, err=self.run_client(command)
        self.assertEqual(code,1)
        self.assertEqual(sent,b"QZ"+command.encode()+b"SZ")
        self.assertIn("自动找零未完成",err)


if __name__ == "__main__":
    unittest.main()
