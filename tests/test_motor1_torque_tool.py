"""Motor-1 observation parsing and pseudo-terminal I/O, without moving hardware."""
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
from motor1_torque import TorqueMonitor


def feedback(tick=100, age=0, torque="-0.500", label="A(id=1)", state="ON", status="0001", faults="NONE"):
    return (f"[{tick} ms] {label} angle=+30.00 deg | speed=-0.100 rad/s"
            f" | torque_motor={torque} Nm | temp=25 C | enabled={state}"
            f" | status=0x{status} | faults={faults} | age={age} ms")


class TorqueToolTest(unittest.TestCase):
    def test_healthy_samples_and_duplicate_feedback(self):
        m = TorqueMonitor()
        self.assertIsNone(m.consume(feedback(label="B(id=2)")))
        self.assertEqual(m.consume(feedback()), feedback())
        m.consume(feedback(tick=120, age=20))
        m.consume(feedback(tick=130, torque="+1.000"))
        self.assertEqual(m.samples, [-.5, 1])
        self.assertIn("mean=0.750 Nm", m.summary())
        self.assertIn("max=1.000 Nm", m.summary())
        m.consume(feedback(tick=2, age=5))  # Wrapped MCU tick.
        m.consume(feedback(tick=3, age=6))
        self.assertEqual(len(m.samples), 3)

    def test_unavailable_disabled_faulty_or_stale_samples_excluded(self):
        m = TorqueMonitor()
        for line in ("[100 ms] A(id=1) NO_DATA", "[100 ms] A(id=1) STALE | age=51 ms",
                     feedback(age=51), feedback(state="OFF", status="0000"),
                     feedback(status="2001", faults="CAN_TIMEOUT"),
                     feedback(torque="nan")):
            self.assertIsNotNone(m.consume(line))
        self.assertEqual(m.samples, [])
        self.assertEqual(m.invalid_lines, 6)
        self.assertIn("未获得正常扭矩样本", m.summary())

    def run_tool(self, response):
        master, slave = pty.openpty()
        tty.setraw(slave)
        process = subprocess.Popen([
            sys.executable, "-B", str(ROOT / "tools/motor1_torque.py"),
            "--device", os.ttyname(slave), "--seconds", ".2",
        ], stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        sent = bytearray()
        try:
            deadline = time.monotonic() + 5
            responded = False
            while process.poll() is None and time.monotonic() < deadline:
                if select.select([master], [], [], .02)[0]:
                    sent.extend(os.read(master, 4096))
                if b"QZ" in sent and not responded:
                    # Deliberately split the first feedback over host read boundaries.
                    os.write(master, response[:17])
                    os.write(master, response[17:])
                    responded = True
            out, err = process.communicate(timeout=1)
            self.assertEqual(bytes(sent), b"QZ")  # Never sends motion or stop commands.
            return process.returncode, out.decode(), err.decode()
        finally:
            if process.poll() is None:
                process.kill()
                process.communicate()
            os.close(slave)
            os.close(master)

    def test_only_motor1_displayed_and_only_query_sent(self):
        lines = [feedback(label="B(id=2)"), feedback(), feedback(tick=120, torque="+0.700")]
        code, out, err = self.run_tool(("\r\n".join(lines)+"\r\n").encode())
        self.assertEqual(code, 0, err)
        self.assertNotIn("B(id=2)", out)
        self.assertIn("A(id=1)", out)
        self.assertIn("正常样本 2", out)
        self.assertIn("max=0.700 Nm", out)

    def test_missing_motor1_and_bad_feedback_fail_explicitly(self):
        for response in (feedback(label="C(id=3)"), "[100 ms] A(id=1) NO_DATA", "ERR FEEDBACK"):
            code, out, err = self.run_tool((response+"\r\n").encode())
            self.assertEqual(code, 1)
            self.assertIn("观测失败", err)
            self.assertNotIn("正常样本 1", out)


if __name__ == "__main__":
    unittest.main()
