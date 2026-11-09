#!/usr/bin/env python3
"""Check retained motor calculations and USB echo without hardware."""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
source = (ROOT / "Core/Src/main.c").read_text()


def section(name):
    return source.split(f"/* USER CODE BEGIN {name} */", 1)[1].split(
        f"/* USER CODE END {name} */", 1)[0]


def function(name):
    match = re.search(r"^static [^\n]*\b" + name + r"\([^;{]*\)\n\{", source, re.M)
    if match is None:
        raise RuntimeError(f"Firmware function not found: {name}")
    end = match.end()
    depth = 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[match.start():end]


names = [
    "Motorevo_FindMotorIndex", "Motorevo_Clamp", "Motorevo_MapU16",
    "Motorevo_UnmapU16", "Motorevo_UnmapU12", "Motorevo_MapU12", "Motorevo_PackMit",
    "Motorevo_ProcessFeedbackFrame", "Motorevo_RunMotorControl",
]

with tempfile.TemporaryDirectory(prefix="dogh7-host-tests-") as directory:
    directory = Path(directory)
    generated = section("PD") + section("PV") + "\n".join(map(function, names))
    (directory / "motor_control_under_test.inc").write_text(generated)
    binary = directory / "test_motor_control"
    subprocess.run([
        "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
        "-Wno-unused-variable", "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
        "-I", str(ROOT / "tests/mocks"), "-I", str(ROOT / "Core/Inc"),
        "-I", str(directory), str(ROOT / "tests/test_motor_control.c"),
        "-lm", "-o", str(binary),
    ], check=True)
    subprocess.run([str(binary)], check=True)

    usb_binary = directory / "test_usb_echo"
    subprocess.run([
        "cc", "-std=c11", "-Wall", "-Wextra", "-Werror",
        "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
        "-DDOGH7_ECHO_DEMO=1", "-I", str(ROOT / "tests/usb_mocks"),
        "-I", str(ROOT / "Core/Inc"), "-I", str(ROOT / "USB_DEVICE/App"),
        str(ROOT / "tests/test_usb_echo.c"), str(ROOT / "Core/Src/usb_echo_demo.c"),
        str(ROOT / "USB_DEVICE/App/usbd_cdc_if.c"), "-o", str(usb_binary),
    ], check=True)
    subprocess.run([str(usb_binary)], check=True)
