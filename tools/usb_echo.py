#!/usr/bin/env python3
"""USB FS CDC echo check and application RTT/goodput benchmark (stdlib only)."""
import argparse
from datetime import datetime, timezone
import glob
import json
from pathlib import Path
import sys
import time

from benchmark_links import Serial, serial_latency, serial_throughput


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", help="USB CDC port, for example /dev/ttyACM0")
    parser.add_argument("--text", default="hello USB FS", help="UTF-8 echo content; no newline added")
    parser.add_argument("--benchmark", action="store_true")
    parser.add_argument("--samples", type=int, default=1000)
    parser.add_argument("--seconds", type=float, default=10)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.samples <= 0 or args.seconds <= 0:
        parser.error("samples and seconds must be positive")
    if args.device is None:
        devices = sorted(glob.glob("/dev/ttyACM*"))
        if len(devices) != 1:
            parser.error("Specify --device /dev/ttyACM0; no unique USB CDC port was found")
        args.device = devices[0]

    result = {"transport": "usb_cdc_fs", "device": args.device,
              "started_utc": datetime.now(timezone.utc).isoformat(),
              "note": "Host application RTT includes Linux/USB. CDC line coding does not limit USB wire speed.",
              "latency": [], "throughput": []}
    link = Serial(args.device, 115200)
    try:
        data = args.text.encode("utf-8")
        if not data:
            parser.error("text must not be empty")
        start = time.perf_counter_ns()
        link.exchange(data)
        result["text_echo"] = {"text": args.text, "bytes": len(data),
                               "rtt_ms": (time.perf_counter_ns() - start) / 1e6}
        # Also exercise NUL, all byte values, and fragmentation across 64-byte packets.
        link.exchange(bytes(range(256)) * 2)
        result["binary_512_echo"] = "passed"
        print("USB echo passed: text and 512 binary bytes are identical", flush=True)
        if args.benchmark:
            for size in (32, 128, 512):
                entry = serial_latency(link, size, args.samples)
                entry["transport"] = "usb_cdc_fs"
                result["latency"].append(entry)
                print(json.dumps({k: v for k, v in entry.items() if k != "rtt_samples_ms"}), flush=True)
            entry = serial_throughput(link, args.seconds)
            entry["transport"] = "usb_cdc_fs"
            result["throughput"].append(entry)
            print(json.dumps(entry), flush=True)
    except BaseException as error:
        result["error"] = repr(error)
        raise
    finally:
        link.close()
        result["finished_utc"] = datetime.now(timezone.utc).isoformat()
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n")


if __name__ == "__main__":
    try:
        main()
    except (OSError, TimeoutError, ValueError) as error:
        print(f"USB echo failed: {error}", file=sys.stderr)
        sys.exit(1)
