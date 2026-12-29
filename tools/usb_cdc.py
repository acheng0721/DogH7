#!/usr/bin/env python3
"""Native USB CDC port and echo measurements (Python standard library only).

The Linux CDC device uses the TTY API; line coding does not limit USB wire speed.
RTT includes the host write and reception of the complete echo.
Throughput counts verified returned payload bytes once.
"""
from collections import deque
import errno
import fcntl
import hashlib
import os
import select
import statistics
import struct
import termios
import time


def payload(sequence, size):
    prefix = struct.pack("!4sI", b"BEN1", sequence)
    return (prefix + hashlib.shake_256(prefix).digest(size))[:size]


def distribution(values):
    ordered = sorted(values)
    if not ordered:
        return {"samples": 0}

    def percentile(p):
        position = (len(ordered) - 1) * p
        lower = int(position)
        return ordered[lower] + (ordered[min(lower + 1, len(ordered) - 1)]
                                 - ordered[lower]) * (position - lower)

    return {"samples": len(ordered), "mean_ms": statistics.mean(ordered),
            "min_ms": ordered[0], "p50_ms": percentile(.50),
            "p95_ms": percentile(.95), "p99_ms": percentile(.99),
            "max_ms": ordered[-1]}


def goodput(byte_count, seconds):
    return {"verified_bytes": byte_count, "elapsed_s": seconds,
            "bytes_per_s": byte_count / seconds,
            "kB_per_s": byte_count / seconds / 1000,
            "Mbit_per_s": byte_count * 8 / seconds / 1e6}


class UsbCdcPort:
    def __init__(self, device):
        # CDC line coding only; the FS bus still operates at 12 Mbit/s.
        speed = termios.B115200
        self.fd = os.open(device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            fcntl.ioctl(self.fd, termios.TIOCEXCL)
            self.previous = termios.tcgetattr(self.fd)
            attr = termios.tcgetattr(self.fd)
            attr[0] = attr[1] = attr[3] = 0
            attr[2] = termios.CS8 | termios.CLOCAL | termios.CREAD
            attr[4] = attr[5] = speed
            attr[6][termios.VMIN] = attr[6][termios.VTIME] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, attr)
            termios.tcflush(self.fd, termios.TCIOFLUSH)
        except BaseException:
            os.close(self.fd)
            raise

    def close(self):
        try:
            termios.tcsetattr(self.fd, termios.TCSANOW, self.previous)
            fcntl.ioctl(self.fd, termios.TIOCNXCL)
        except (OSError, termios.error) as error:
            # A board reset removes the old CDC node. Preserve the original
            # transfer error and still release the descriptor in that case.
            if error.args[0] not in (errno.EIO, errno.ENODEV, errno.ENXIO):
                raise
        finally:
            os.close(self.fd)

    def exchange(self, data, timeout=2):
        deadline = time.perf_counter() + timeout
        written = 0
        received = bytearray()
        while len(received) < len(data):
            remaining = deadline - time.perf_counter()
            if remaining <= 0:
                raise TimeoutError(f"USB CDC echo {len(received)}/{len(data)} bytes")
            readable, writable, _ = select.select(
                [self.fd], [self.fd] if written < len(data) else [], [], remaining)
            if writable:
                written += os.write(self.fd, data[written:])
            if readable:
                received.extend(os.read(self.fd, len(data) - len(received)))
        if received != data:
            raise ValueError("USB CDC echo content mismatch")


def echo_latency(link, size, count):
    for sequence in range(20):
        link.exchange(payload(sequence, size))
    samples = []
    for sequence in range(count):
        data = payload(sequence + 20, size)
        start = time.perf_counter_ns()
        link.exchange(data)
        samples.append((time.perf_counter_ns() - start) / 1e6)
    return {"transport": "usb_cdc_fs", "payload_bytes": size,
            "requested": count, "errors": 0, **distribution(samples),
            "rtt_samples_ms": samples}


def echo_throughput(link, seconds, size=512, window_bytes=4096):
    """Keep both full-duplex directions busy; bound outstanding bytes and verify all."""
    pending = deque()
    outstanding = sent = received = sequence = 0
    expected = bytearray()
    start = time.perf_counter()
    stop_send = start + seconds
    last_progress = start
    while time.perf_counter() < stop_send or outstanding:
        now = time.perf_counter()
        if now - last_progress > 2:
            raise TimeoutError(f"USB CDC stalled with {outstanding} bytes outstanding")
        can_send = now < stop_send and outstanding < window_bytes
        readable, writable, _ = select.select([link.fd], [link.fd] if can_send else [], [], .1)
        if writable:
            if not pending:
                pending.append(payload(sequence, min(size, window_bytes - outstanding)))
                sequence += 1
            data = pending[0]
            n = os.write(link.fd, data)
            expected.extend(data[:n])
            sent += n
            outstanding += n
            pending.popleft()
            if n < len(data):
                pending.appendleft(data[n:])
        if readable:
            data = os.read(link.fd, 16384)
            if data != expected[:len(data)]:
                raise ValueError(f"USB CDC stream mismatch at byte {received}")
            del expected[:len(data)]
            received += len(data)
            outstanding -= len(data)
            last_progress = time.perf_counter()
    elapsed = time.perf_counter() - start
    return {"transport": "usb_cdc_fs", "write_chunk_bytes": size,
            "window_bytes": window_bytes, "send_duration_s": seconds,
            "sent_bytes": sent, "errors": 0, **goodput(received, elapsed)}
