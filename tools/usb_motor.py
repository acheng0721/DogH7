#!/usr/bin/env python3
"""Control DogH7's three motors via native USB CDC; Python standard library only."""
import argparse
import glob
import math
import os
import re
import select
import sys
import time

from usb_cdc import UsbCdcPort


def validate(command):
    if command in ("SE", "QE"):
        return command
    decimal = r"[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)"
    position = re.fullmatch(
        "".join(rf"{axis}L({decimal})V({decimal})" for axis in "ABC") + "E",
        command,
    ) or re.fullmatch(
        "".join(rf"L{axis}({decimal})V{axis}({decimal})" for axis in "ABC") + "E",
        command,
    )
    legacy = re.fullmatch(rf"([LV])A({decimal})B({decimal})C({decimal})E", command)
    if len(command) >= 64 or (position is None and legacy is None):
        raise ValueError("命令格式：AL30V0.3BL30V0.3CL30V0.3E、VA0.3B0.3C0.3E、SE 或 QE")
    numbers = list(map(float, position.groups() if position else legacy.group(2, 3, 4)))
    if not all(map(math.isfinite, numbers)):
        raise ValueError("数值必须有限")
    if position or legacy[1] == "L":
        angles = numbers[::2] if position else numbers
        if not all(lower <= angle <= upper for angle, (lower, upper) in
                   zip(angles, ((0, 90), (0, 90), (-35, 35)))):
            raise ValueError("A、B 角度范围为 0～90 度，C 为 -35～35 度")
        if position and not all(0 < speed <= limit for speed, limit in
                                zip(numbers[1::2], (1, 3, 3))):
            raise ValueError("位置速度须为正数：A ≤1 rad/s，B、C ≤3 rad/s")
    elif not all(-limit <= speed <= limit for speed, limit in zip(numbers, (1, 3, 3))):
        raise ValueError("输出轴速度范围：A ±1 rad/s，B/C ±3 rad/s")
    return command


def write_all(fd, data):
    deadline = time.monotonic() + 0.5
    while data:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("USB 写入超时")
        if select.select([], [fd], [], remaining)[1]:
            try:
                count = os.write(fd, data)
            except BlockingIOError:
                continue
            data = data[count:]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", help="例如 /dev/ttyACM0；默认寻找唯一 CDC 端口")
    parser.add_argument("--command", default="QE", help="默认 QE 只查询电机反馈")
    parser.add_argument("--seconds", type=float, default=2.0, help="接收持续秒数，默认 2")
    parser.add_argument("--rate", type=float, help="可选速度命令重发频率 Hz；默认只发送一次")
    args = parser.parse_args()
    try:
        validate(args.command)
    except ValueError as error:
        parser.error(str(error))
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("seconds 必须为有限正数")
    if args.rate is not None and (not math.isfinite(args.rate) or not 0 < args.rate <= 200):
        parser.error("rate 必须大于 0 且不超过 200 Hz")
    if args.device is None:
        devices = sorted(glob.glob("/dev/ttyACM*"))
        if len(devices) != 1:
            parser.error("请通过 --device 指定 USB CDC 端口")
        args.device = devices[0]

    link = UsbCdcPort(args.device)
    velocity = args.command.startswith("V")
    received = bytearray()
    received_any = False
    try:
        print(f"USB: {args.device}；发送 {args.command}", flush=True)
        start = time.monotonic()
        deadline, next_send = start + args.seconds, start
        sent = False
        while time.monotonic() < deadline:
            now = time.monotonic()
            if (not sent or (velocity and args.rate is not None)) and now >= next_send:
                write_all(link.fd, args.command.encode("ascii"))
                if args.rate is not None:
                    next_send = time.monotonic() + 1.0 / args.rate
                sent = True
            if select.select([link.fd], [], [], min(0.02, max(0, deadline-now)))[0]:
                try:
                    data = os.read(link.fd, 4096)
                except BlockingIOError:
                    continue
                if not data:
                    raise OSError("USB 连接已断开")
                received_any = True
                received.extend(data)
                while b"\n" in received:
                    line, _, received = received.partition(b"\n")
                    text = line.decode("ascii", errors="replace").rstrip("\r")
                    print(text, flush=True)
                    if text.startswith("ERR "):
                        raise ValueError(f"板端报告：{text}")
                if len(received) > 4096:
                    raise ValueError("未收到合法的换行反馈；请确认烧录的是 USB 电机固件")
        if not received_any:
            raise TimeoutError("未收到板子反馈，请检查是否烧录 Debug / Release 电机固件")
    finally:
        if velocity:
            try:
                write_all(link.fd, b"SE")
                print("已发送 SE，结束速度运动并保持当前位置", flush=True)
            except (OSError, TimeoutError) as error:
                print(f"停止指令发送失败：{error}；请确认电机状态，速度指令会保持到限位或停止", file=sys.stderr)
        link.close()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("已结束", file=sys.stderr)
        sys.exit(130)
    except (OSError, TimeoutError, ValueError) as error:
        print(f"USB 控制失败：{error}", file=sys.stderr)
        sys.exit(1)
