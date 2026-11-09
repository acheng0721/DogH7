"""Exercise the actual PC client against a localhost UDP board simulator."""
from pathlib import Path
import socket
import subprocess
import sys
import threading
import unittest

ROOT = Path(__file__).resolve().parents[1]
CLIENT = ROOT / "tools/motor_udp.py"


class ClientTest(unittest.TestCase):
    def run_client(self, command, reply=True, interval="0.005"):
        packets = []
        stop = threading.Event()
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as board, \
                socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as unrelated:
            board.bind(("127.0.0.1", 0))
            unrelated.bind(("127.0.0.1", 0))
            board.settimeout(0.03)
            # The program requires a nonzero explicitly chosen source port.
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reservation:
                reservation.bind(("127.0.0.1", 0))
                client_port = reservation.getsockname()[1]

            def serve():
                while not stop.is_set():
                    try:
                        payload, source = board.recvfrom(2048)
                    except socket.timeout:
                        continue
                    packets.append((payload, source))
                    if reply:
                        unrelated.sendto(b"UNEXPECTED_SOURCE", source)
                        board.sendto(b"M1=+10.000deg,M2=+20.000deg\r\n", source)

            worker = threading.Thread(target=serve)
            worker.start()
            try:
                result = subprocess.run([
                    sys.executable, str(CLIENT), "--board", "127.0.0.1",
                    "--port", str(board.getsockname()[1]), "--local-ip", "127.0.0.1",
                    "--local-port", str(client_port), "--command", command,
                    "--duration", "0.35", "--interval", interval,
                ], capture_output=True, text=True, timeout=5)
            finally:
                stop.set()
                worker.join(timeout=1)
            self.assertFalse(worker.is_alive())
            self.assertTrue(all(source[1] == client_port for _, source in packets))
        return result, [payload for payload, _ in packets]

    def test_velocity_refresh_feedback_and_stop(self):
        result, packets = self.run_client("VA0.3B0.3E")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertGreaterEqual(packets.count(b"VA0.3B0.3E"), 3)
        self.assertEqual(packets[-3:], [b"VA0B0E"] * 3)
        self.assertIn("M1=+10.000deg,M2=+20.000deg", result.stdout)
        self.assertNotIn("UNEXPECTED_SOURCE", result.stdout)

    def test_position_is_one_packet(self):
        result, packets = self.run_client("LA10B20E")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(packets, [b"LA10B20E"])

    def test_no_feedback_is_reported(self):
        result, packets = self.run_client("VA0.3B0.3E", reply=False)
        self.assertEqual(result.returncode, 1)
        self.assertIn("未收到角度反馈", result.stderr)
        self.assertEqual(packets[-3:], [b"VA0B0E"] * 3)

    def test_fast_refresh_does_not_wait_for_feedback(self):
        result, packets = self.run_client("VA0.3B0.3E", reply=False, interval="0.01")
        self.assertEqual(result.returncode, 1)
        # A fixed 50 ms socket timeout would allow only about seven sends here.
        self.assertGreaterEqual(packets.count(b"VA0.3B0.3E"), 15)

    def test_invalid_send_interval(self):
        for interval in ["0", "-0.001", "nan", "inf"]:
            with self.subTest(interval=interval):
                result = subprocess.run([
                    sys.executable, str(CLIENT), "--command", "VA0.3B0.3E",
                    "--interval", interval,
                ], capture_output=True, text=True, timeout=5)
                self.assertEqual(result.returncode, 2)
                self.assertNotIn("Traceback", result.stderr)

    def test_invalid_arguments_do_not_send(self):
        for command in ["LA1B2", "VA1B2ELA1B2E", "VA١B2E", "VANaNB2E"]:
            with self.subTest(command=command):
                result = subprocess.run([sys.executable, str(CLIENT), "--command", command],
                                        capture_output=True, text=True, timeout=5)
                self.assertEqual(result.returncode, 2)
                self.assertNotIn("Traceback", result.stderr)


if __name__ == "__main__":
    unittest.main()
