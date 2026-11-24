#!/usr/bin/env python3
"""Send motor-1-only commands after verifying Motor1Calibration firmware."""
import sys

from usb_motor import main


if __name__ == "__main__":
    try:
        main(single_axis=True)
    except KeyboardInterrupt:
        print("已结束", file=sys.stderr)
        sys.exit(130)
    except (OSError, TimeoutError, ValueError) as error:
        print(f"1 号标定控制失败：{error}", file=sys.stderr)
        sys.exit(1)
