#!/usr/bin/env python3
"""Control DogH7's twelve motors (FDCAN1 A..F + FDCAN2 a..f) via native USB CDC."""
import argparse
import glob
import math
import os
import re
import select
import sys
import termios
import time

from usb_cdc import UsbCdcPort


AXES = "ABCDEFabcdef"
POSITION_LIMITS = ((-25, 65), (-90, 0), (-90, 90)) * 4
SINGLE_AXIS_POSITION_LIMITS = ((0, 90),)
SPEED_LIMITS = (1, 3, 3) * 4
MAX_COMMAND_LENGTH = 512


def startup_position_errors(snapshot):
    """Match the board's 5 degree feedback margin before clamping any PD target."""
    return [f"{ax}={snapshot[ax].angle_deg:+.2f}°"
            for ax, (lo, hi) in zip(AXES, POSITION_LIMITS)
            if not lo - 5.0 <= snapshot[ax].angle_deg <= hi + 5.0]


def validate(command, single_axis=False):
    if command in ("SZ", "QZ"):
        return command
    if not single_axis and (command in ("LZ", "LCZ", "LDZ") or
                            re.fullmatch(rf"LD[{AXES}]Z", command)):
        return command
    if single_axis and command == "OAZ":
        return command
    axes = "A" if single_axis else AXES
    if re.fullmatch(rf"ZERO[{axes}]", command):
        return command
    decimal = r"[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)"
    if single_axis and command.startswith("H"):
        home = re.fullmatch(rf"HAT({decimal})V({decimal})D({decimal})M({decimal})Z", command)
        if home is None or len(command) > MAX_COMMAND_LENGTH:
            raise ValueError("自动找零格式：HAT<接触扭矩>V<速度>D<最大行程度数>M<中止扭矩>Z")
        threshold, speed, travel, abort = map(float, home.groups())
        if not (all(map(math.isfinite, (threshold, speed, travel, abort))) and
                .05 <= threshold < abort <= 50 and .005 <= speed <= .3 and 5 < travel <= 90):
            raise ValueError("找零参数：0.05≤T<M≤50 Nm，0.005≤V≤0.3 rad/s，5<D≤90 度")
        return command
    position_speed = re.fullmatch(
        "".join(rf"{axis}L({decimal})V({decimal})" for axis in axes) + "Z", command,
    )
    position_pd = None if single_axis else re.fullmatch(
        "".join(rf"{axis}L({decimal})" for axis in axes) + "Z", command,
    )
    position = position_speed or position_pd
    has_speed = position_speed is not None
    velocity = re.fullmatch(
        "V" + "".join(rf"{axis}({decimal})" for axis in axes) + "Z", command,
    )
    if len(command) > MAX_COMMAND_LENGTH or (position is None and velocity is None):
        if single_axis:
            raise ValueError("1 号标定命令：AL30V0.03Z、VA-0.03Z、SZ、QZ、OAZ 或 ZEROA")
        raise ValueError(
            "命令格式：AL30...fL30Z（MIT纯PD）、AL30V0.3...fL30V0.3Z（位置+速度）、"
            "VA0...f0Z（速度）、SZ、QZ 或 ZEROA～ZEROf"
        )
    numbers = list(map(float, (position or velocity).groups()))
    if not all(map(math.isfinite, numbers)):
        raise ValueError("数值必须有限")
    if position:
        angles = numbers[::2] if has_speed else numbers
        limits = SINGLE_AXIS_POSITION_LIMITS if single_axis else POSITION_LIMITS
        if not all(lower <= angle <= upper for angle, (lower, upper) in
                   zip(angles, limits)):
            raise ValueError("1 号角度范围为 0～90 度" if single_axis else
                             "URDF 角度范围：A/D/a/d 为 -25～65 度，B/E/b/e 为 -90～0 度，C/F/c/f 为 -90～90 度")
        if has_speed and not all(0 < speed <= limit for speed, limit in zip(numbers[1::2], SPEED_LIMITS)):
            raise ValueError("1 号位置速度须为正数且 ≤1 rad/s" if single_axis else
                             "位置速度须为正数：A/D/a/d ≤1 rad/s，B/C/E/F/b/c/e/f ≤3 rad/s")
    elif not all(-limit <= speed <= limit for speed, limit in zip(numbers, SPEED_LIMITS)):
        raise ValueError("1 号输出轴速度范围：±1 rad/s" if single_axis else
                         "输出轴速度范围：A/D/a/d ±1 rad/s，B/C/E/F/b/c/e/f ±3 rad/s")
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


def require_motor1_profile(link):
    """Verify the firmware before sending any calibration control command."""
    write_all(link.fd, b"QZ")
    deadline = time.monotonic() + 2
    received = bytearray()
    while time.monotonic() < deadline:
        if not select.select([link.fd], [], [], .05)[0]:
            continue
        try:
            data = os.read(link.fd, 4096)
        except BlockingIOError:
            continue
        if not data:
            raise OSError("USB 连接已断开")
        received.extend(data)
        while b"\n" in received:
            line, _, received = received.partition(b"\n")
            if line == b"MODE MOTOR1_CALIBRATION\r":
                return
        if len(received) > 4096:
            break
    raise ValueError("未确认 Motor1Calibration 固件，已拒绝发送控制指令；请先烧录对应版本")


def main(single_axis=False):
    parser = argparse.ArgumentParser(description=(
        "仅控制 1 号电机并显示反馈，需要 Motor1Calibration 固件。" if single_axis else __doc__))
    parser.add_argument("--device", help="例如 /dev/ttyACM0；默认寻找唯一 CDC 端口")
    parser.add_argument("--command", default="QZ", help="默认 QZ 只查询电机反馈；也支持 LZ/LDAZ/LDZ/LCZ 读取单片机动作误差记录")
    parser.add_argument("--seconds", type=float, help="接收秒数：普通命令默认 2，日志导出默认 8，自动找零默认最多 150")
    parser.add_argument("--rate", type=float, help="可选速度命令重发频率 Hz；默认只发送一次")
    parser.add_argument("--out", help="可选：配合 LZ/LDZ/LD<轴>Z 将纯净的日志或 CSV 另存到文件")
    args = parser.parse_args()
    try:
        validate(args.command, single_axis=single_axis)
    except ValueError as error:
        parser.error(str(error))
    homing = single_axis and args.command.startswith("H")
    zeroing = args.command.startswith("ZERO")
    log_cmd = (not single_axis) and args.command.startswith("L")
    if args.seconds is None:
        args.seconds = 150 if homing else (8 if log_cmd else 2)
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
    velocity = False
    homing_started = homing_acknowledged = homing_done = False
    received = bytearray()
    received_any = False
    try:
        if single_axis:
            require_motor1_profile(link)
        if log_cmd or (link.previous[3] & termios.ECHO):
            # Flush any Linux TTY ECHO bounce and stale USB IN FIFO bytes after open().
            write_all(link.fd, b"\n")
            drain_until = time.monotonic() + 0.14
            while time.monotonic() < drain_until:
                if select.select([link.fd], [], [], 0.02)[0]:
                    try:
                        os.read(link.fd, 4096)
                    except BlockingIOError:
                        pass
        velocity = args.command.startswith("V")
        print(f"USB: {args.device}；发送 {args.command}", flush=True)
        start = time.monotonic()
        deadline, next_send = start + args.seconds, start
        sent = False
        log_capturing = False
        log_lines = []
        while time.monotonic() < deadline:
            now = time.monotonic()
            if (not sent or (velocity and args.rate is not None)) and now >= next_send:
                write_all(link.fd, (args.command + ("\n" if zeroing else "")).encode("ascii"))
                if homing:
                    homing_started = True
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
                    if log_cmd:
                        if text == "OK LOG CLEAR":
                            print(text, flush=True)
                            return
                        if text.startswith("LOG SUMMARY") or text.startswith("LOG DUMP") or text == "LOG EMPTY":
                            log_capturing = True
                        if log_capturing:
                            if not args.out or text.startswith("LOG "):
                                print(text, flush=True)
                            if text not in ("LOG END", "LOG DUMP END"):
                                log_lines.append(text)
                            if text in ("LOG END", "LOG DUMP END"):
                                if args.out:
                                    with open(args.out, "w", encoding="utf-8") as fh:
                                        fh.write("\n".join(log_lines) + "\n")
                                    print(f"已保存到 {args.out}（共 {len(log_lines)} 行）", flush=True)
                                return
                        if text.startswith("ERR "):
                            raise ValueError(f"板端报告：{text}")
                        continue
                    print(text, flush=True)
                    if text.startswith("ERR "):
                        raise ValueError(f"板端报告：{text}")
                    if zeroing and text == f"OK ZERO {args.command[-1]} FLASH":
                        return
                    if homing:
                        if text == "OK HOME A START":
                            homing_acknowledged = True
                        if homing_acknowledged and text.startswith("HOME A FAILED"):
                            raise ValueError(f"自动找零失败：{text}")
                        if homing_acknowledged and (text.startswith("OK HOME A DONE ") or
                                                     text.startswith("HOME A DONE |")):
                            homing_done = True
                            return
                if len(received) > 4096:
                    raise ValueError("未收到合法的换行反馈；请确认烧录的是 USB 电机固件")
        if log_cmd:
            raise TimeoutError("未收到完整的单片机动作记录回复（LOG END / LOG DUMP END）")
        if zeroing:
            raise TimeoutError("未收到驱动器设零确认，请先用 QZ 检查实际角度")
        if not received_any:
            raise TimeoutError("未收到板子反馈，请检查是否烧录 Debug / Release 电机固件")
        if homing and not homing_done:
            raise TimeoutError("自动找零未完成，取消本次找零")
    finally:
        if velocity or (homing_started and not homing_done):
            try:
                write_all(link.fd, b"SZ")
                print("已发送 SZ，取消自动找零" if homing else
                      "已发送 SZ，结束速度运动并保持当前位置", flush=True)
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
