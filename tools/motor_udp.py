#!/usr/bin/env python3
"""Send DogH7 commands and display angle feedback using Python's standard library."""
import argparse
import ipaddress
import math
import re
import socket
import sys
import time


def command_bytes(value):
    number = r"[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)"
    if not re.fullmatch(rf"[LV]A{number}B{number}E", value) or len(value) > 25:
        raise argparse.ArgumentTypeError("命令格式应为 LA30B30E 或 VA0.3B0.3E")
    return value.encode("ascii")


def nonnegative(value):
    result = float(value)
    if not math.isfinite(result) or result < 0:
        raise argparse.ArgumentTypeError("请输入非负数")
    return result


def positive(value):
    result = nonnegative(value)
    if result == 0:
        raise argparse.ArgumentTypeError("发送间隔必须大于 0")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--board", default="192.168.10.50")
    parser.add_argument("--port", type=int, default=5000)
    parser.add_argument("--local-ip", default="0.0.0.0")
    parser.add_argument("--local-port", type=int, default=5001)
    parser.add_argument("--command", type=command_bytes, required=True)
    parser.add_argument("--duration", type=nonnegative, default=5.0,
                        help="观察/运行秒数，0 表示持续运行，Ctrl+C 结束")
    parser.add_argument("--interval", type=positive, default=0.005,
                        help="速度命令重发间隔，单位秒，默认 0.005（目标 200 Hz）")
    args = parser.parse_args()
    try:
        board_ip = str(ipaddress.IPv4Address(args.board))
    except ipaddress.AddressValueError as error:
        parser.error(str(error))
    if not (1 <= args.port <= 65535 and 1 <= args.local_port <= 65535):
        parser.error("端口应为 1～65535")

    destination = (board_ip, args.port)
    velocity_mode = args.command.startswith(b"V")
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind((args.local_ip, args.local_port))
        sock.settimeout(0.05)
        start = time.monotonic()
        next_send = start
        received = 0
        print(f"本地 UDP 端口 {sock.getsockname()[1]} → {board_ip}:{args.port}")
        print(f"速度命令每 {args.interval * 1000:g} ms 重发；Ctrl+C 结束。" if velocity_mode
              else "位置命令发送一次；观察角度反馈，Ctrl+C 结束。")
        try:
            while args.duration == 0 or time.monotonic() - start < args.duration:
                now = time.monotonic()
                if now >= next_send:
                    sock.sendto(args.command, destination)
                    # L is deliberately a one-shot command; UDP does not guarantee delivery.
                    next_send = now + args.interval if velocity_mode else math.inf
                # Do not let recvfrom's idle timeout delay the next command.
                wait = 0.05
                if velocity_mode:
                    wait = min(wait, max(0.0001, next_send - time.monotonic()))
                sock.settimeout(wait)
                try:
                    payload, source = sock.recvfrom(2048)
                except socket.timeout:
                    continue
                if source != destination:
                    continue
                print(payload.decode("ascii", errors="replace").rstrip("\r\n"), flush=True)
                received += 1
        except KeyboardInterrupt:
            pass
        finally:
            if velocity_mode:
                # Best-effort stop; firmware also stops integrating after 500 ms without commands.
                for _ in range(3):
                    try:
                        sock.sendto(b"VA0B0E", destination)
                    except OSError:
                        break
                    time.sleep(0.02)
                print("已发送零速度命令。")
        if received == 0:
            print("未收到角度反馈，请检查接线、网卡地址、UDP 端口及防火墙。", file=sys.stderr)
            return 1
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except OSError as error:
        print(f"网络通信失败：{error}", file=sys.stderr)
        sys.exit(1)
