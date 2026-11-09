#!/usr/bin/env python3
"""Compile actual firmware functions against a W5500 SPI/socket model, without hardware."""
from pathlib import Path
import re
import subprocess
import sys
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
    "Motorevo_ProcessFeedbackFrame", "Motorevo_RunMotorControl", "Motorevo_ParseNumber",
    "Motorevo_ParseCommand", "Motorevo_StopNetworkVelocity", "Motorevo_ProcessUdpCommand",
    "Motorevo_ServiceNetwork", "Motorevo_FormatSignedMilli", "Motorevo_ServiceFeedbackNetwork",
]

with tempfile.TemporaryDirectory(prefix="dogh7-host-tests-") as directory:
    directory = Path(directory)
    generated = section("PD") + section("PV") + "\n".join(map(function, names))
    (directory / "motor_control_under_test.inc").write_text(generated)
    binary = directory / "test_network"
    subprocess.run([
        "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
        "-Wno-unused-variable", "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
        "-I", str(ROOT / "tests/mocks"), "-I", str(ROOT / "Core/Inc"),
        "-I", str(directory), str(ROOT / "tests/test_network.c"),
        str(ROOT / "Core/Src/w5500_udp.c"), str(ROOT / "Core/Src/udp_echo_demo.c"),
        "-lm", "-o", str(binary),
    ], check=True)
    subprocess.run([str(binary)], check=True)

subprocess.run([sys.executable, "-B", "-m", "unittest", "discover", "-s",
                str(ROOT / "tests"), "-p", "test_motor_udp_client.py"], check=True)
