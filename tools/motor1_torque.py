#!/usr/bin/env python3
"""Observe motor 1 torque over USB CDC; sends QZ only, never a motion command."""
import argparse
import glob
import math
import os
import re
import select
import statistics
import sys
import time

from usb_cdc import UsbCdcPort
from usb_motor import write_all


LABEL = re.compile(r"^\[(\d+) ms\] A\(id=1\) (.*)$")
VALUE = r"([+-]?[0-9]+\.[0-9]+)"
FEEDBACK = re.compile(
    rf"angle={VALUE} deg \| speed={VALUE} rad/s \| torque_motor={VALUE} Nm"
    r" \| temp=-?[0-9]+ C \| enabled=(ON|OFF) \| status=0x([0-9A-Fa-f]{4})"
    r" \| faults=([^\r\n]+) \| age=([0-9]+) ms"
)


class TorqueMonitor:
    def __init__(self):
        self.samples = []
        self.last_feedback_tick = None
        self.motor_lines = 0
        self.invalid_lines = 0

    def consume(self, line):
        """Return a motor-1 line to display; collect only fresh, enabled, healthy samples."""
        label = LABEL.fullmatch(line)
        if label is None:
            return None
        self.motor_lines += 1
        values = FEEDBACK.fullmatch(label[2])
        if values is None:
            self.invalid_lines += 1
            return line
        angle, speed, torque = map(float, values.group(1, 2, 3))
        status, age = int(values[5], 16), int(values[7])
        if (not all(map(math.isfinite, (angle, speed, torque))) or
                age > 50 or values[4] != "ON" or status != 1 or values[6] != "NONE"):
            self.invalid_lines += 1
            return line + " [不计入正常扭矩统计]"
        # Periodic reports and QZ can describe the same CAN sample. Deduplicate it,
        # including when the MCU's millisecond counter wraps around.
        feedback_tick = (int(label[1]) - age) & 0xffffffff
        if feedback_tick != self.last_feedback_tick:
            self.samples.append(torque)
            self.last_feedback_tick = feedback_tick
        return line

    def summary(self):
        if not self.samples:
            return "未获得正常扭矩样本；检查 1 号反馈、使能及故障状态。"
        magnitude = sorted(map(abs, self.samples))
        p95 = magnitude[max(0, math.ceil(.95 * len(magnitude)) - 1)]
        return (f"正常样本 {len(magnitude)}；扭矩绝对值 mean={statistics.mean(magnitude):.3f} Nm"
                f" | p95={p95:.3f} Nm | max={magnitude[-1]:.3f} Nm"
                f"；异常/无效反馈 {self.invalid_lines} 行。")


def observe(link, seconds, monitor):
    write_all(link.fd, b"QZ")
    deadline = time.monotonic() + seconds
    received = bytearray()
    while time.monotonic() < deadline:
        if not select.select([link.fd], [], [], min(.1, max(0, deadline-time.monotonic())))[0]:
            continue
        try:
            data = os.read(link.fd, 4096)
        except BlockingIOError:
            continue
        if not data:
            raise OSError("USB 连接已断开")
        received.extend(data)
        while b"\n" in received:
            raw, _, received = received.partition(b"\n")
            line = raw.decode("ascii", errors="replace").rstrip("\r")
            if line.startswith("ERR "):
                raise ValueError(f"板端报告：{line}")
            motor_line = monitor.consume(line)
            if motor_line is not None:
                print(motor_line, flush=True)
        if len(received) > 4096:
            raise ValueError("反馈缺少换行，请确认使用 Debug / Release 电机固件")
    if monitor.motor_lines == 0:
        raise TimeoutError("未收到 A(id=1) 反馈，请确认端口及固件")
    if not monitor.samples:
        raise ValueError("1 号没有正常、近期、已使能的扭矩反馈")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", help="例如 /dev/ttyACM0，默认寻找唯一 CDC 端口")
    parser.add_argument("--seconds", type=float, default=10, help="观测秒数，默认 10")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("seconds 必须为有限正数")
    if args.device is None:
        devices = sorted(glob.glob("/dev/ttyACM*"))
        if len(devices) != 1:
            parser.error("请通过 --device 指定 USB CDC 端口")
        args.device = devices[0]
    monitor = TorqueMonitor()
    link = UsbCdcPort(args.device)
    print(f"只观测 1 号电机：{args.device}，发送 QZ 查询，持续 {args.seconds:g} 秒。", flush=True)
    try:
        observe(link, args.seconds, monitor)
    finally:
        link.close()
        print(monitor.summary(), flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("观测已结束。", file=sys.stderr)
        sys.exit(130)
    except (OSError, ValueError, TimeoutError) as error:
        print(f"观测失败：{error}", file=sys.stderr)
        sys.exit(1)
