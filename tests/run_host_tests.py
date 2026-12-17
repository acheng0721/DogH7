#!/usr/bin/env python3
"""Check motor calculations, USB control and USB echo without hardware."""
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
    "Motorevo_PackRawMit",
    "Motorevo_ProcessFeedbackFrame", "Motorevo_ResetPositionReference",
    "Motorevo_StepPositionReference", "Motorevo_RunMotorControl", "Motorevo_PositionOutsideLimits",
    "Motorevo_TorqueOutsideLimit",
]

with tempfile.TemporaryDirectory(prefix="dogh7-host-tests-") as directory:
    directory = Path(directory)
    homing_binary = directory / "test_motor_homing"
    subprocess.run([
        "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
        "-fno-omit-frame-pointer", "-I", str(ROOT / "Core/Inc"),
        str(ROOT / "tests/test_motor_homing.c"), str(ROOT / "Core/Src/motor_homing.c"),
        "-lm", "-o", str(homing_binary),
    ], check=True)
    subprocess.run([str(homing_binary)], check=True)

    vl53l0x_binary = directory / "test_vl53l0x"
    subprocess.run([
        "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
        "-fno-omit-frame-pointer", "-I", str(ROOT / "Core/Inc"),
        str(ROOT / "tests/test_vl53l0x.c"), str(ROOT / "Core/Src/vl53l0x.c"),
        "-o", str(vl53l0x_binary),
    ], check=True)
    subprocess.run([str(vl53l0x_binary)], check=True)

    wt_imu_binary = directory / "test_wt_imu_protocol"
    subprocess.run([
        "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
        "-fno-omit-frame-pointer", "-I", str(ROOT / "Core/Inc"),
        str(ROOT / "tests/test_wt_imu_protocol.c"), str(ROOT / "Core/Src/wt_imu_protocol.c"),
        "-lm", "-o", str(wt_imu_binary),
    ], check=True)
    subprocess.run([str(wt_imu_binary)], check=True)

    motion_log_binary = directory / "test_motion_log"
    subprocess.run([
        "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
        "-fno-omit-frame-pointer", "-I", str(ROOT / "Core/Inc"),
        str(ROOT / "tests/test_motion_log.c"), str(ROOT / "Core/Src/motion_log.c"),
        "-lm", "-o", str(motion_log_binary),
    ], check=True)
    subprocess.run([str(motion_log_binary)], check=True)
    generated = ('#include "motor_velocity_reference.h"\n' + section("PD") + section("PV")
                 + "\n".join(map(function, names)))
    (directory / "motor_control_under_test.inc").write_text(generated)
    bus_handle_guard = (
        "#ifndef MOTOREVO_BUS_HANDLE_DEFINED\n"
        "#define MOTOREVO_BUS_HANDLE_DEFINED\n"
        + function("Motorevo_BusHandle")
        + "\n#endif\n"
    )
    (directory / "motor_can_under_test.inc").write_text(
        bus_handle_guard + "\n".join(map(function, [
            "Motorevo_TryStartup", "Motorevo_RunControlCycle", "Motorevo_ServiceFaultRecovery",
        ]))
    )
    binary = directory / "test_motor_control"
    subprocess.run([
        "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
        "-Wno-unused-variable", "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
        "-DDOGH7_HOST_TEST=1", "-DDOGH7_VL53L0X_ONLY_LOG=0",
        "-I", str(ROOT / "tests/mocks"), "-I", str(ROOT / "Core/Inc"),
        "-I", str(directory), str(ROOT / "tests/test_motor_control.c"),
        str(ROOT / "Core/Src/motion_log.c"),
        "-lm", "-o", str(binary),
    ], check=True)
    subprocess.run([str(binary)], check=True)

    trajectory_binary = directory / "test_position_reference"
    subprocess.run([
        "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
        "-Wno-unused-variable", "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
        "-DDOGH7_HOST_TEST=1", "-DDOGH7_VL53L0X_ONLY_LOG=0",
        "-DDOGH7_MOTOR1_CALIBRATION=1",
        "-I", str(ROOT / "tests/mocks"), "-I", str(ROOT / "Core/Inc"),
        "-I", str(directory), str(ROOT / "tests/test_position_reference.c"),
        "-lm", "-o", str(trajectory_binary),
    ], check=True)
    subprocess.run([str(trajectory_binary)], check=True)

    position_binary = directory / "test_position_speed"
    subprocess.run([
        "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
        "-Wno-unused-variable", "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
        "-DDOGH7_HOST_TEST=1", "-DDOGH7_VL53L0X_ONLY_LOG=0",
        "-I", str(ROOT / "tests/mocks"), "-I", str(ROOT / "Core/Inc"),
        "-I", str(directory), str(ROOT / "tests/test_position_speed.c"),
        "-lm", "-o", str(position_binary),
    ], check=True)
    subprocess.run([str(position_binary)], check=True)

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

    usb_functions = [
        "Motorevo_HasFreshFeedback", "Motorevo_HoldPosition",
        "Motorevo_FormatFeedbackValue", "Motorevo_FormatFaults", "Motorevo_ReportFeedback",
        "Motorevo_UsbError", "Motorevo_CheckMotionPositionLimits",
        "Motorevo_CheckActiveMotionPositionLimits",
        "Motorevo_StartDriveZero", "Motorevo_ServiceDriveZero",
        "Motorevo_ApplyUsbCommand", "Motorevo_ServiceUsb",
    ]
    homing_functions = ["Motorevo_ReportCalibrationCanStatus", "Motorevo_HomingSample", "Motorevo_StopHomingOutput",
                        "Motorevo_CommitSoftwareZero", "Motorevo_StartHoming",
                        "Motorevo_RunHoming", "Motorevo_ReportTorque"]
    usb_functions_text = bus_handle_guard + "\n".join(map(function, usb_functions[:4]))
    usb_functions_text += "\n#if DOGH7_MOTOR1_CALIBRATION\n" + function("Motorevo_ReportHomingStatus") + "\n#endif\n"
    usb_functions_text += "\n" + "\n".join(map(function, usb_functions[4:6]))
    usb_functions_text += "\n#if !DOGH7_MOTOR1_CALIBRATION\n" + "\n".join(map(function, [
        "Motorevo_FormatCenti", "Motorevo_StartMotionLogTx", "Motorevo_ServiceMotionLogTx",
    ])) + "\n#endif\n"
    usb_functions_text += "\n" + "\n".join(map(function, usb_functions[6:8]))
    usb_functions_text += "\n" + function("Motorevo_ReportCommandFeedback")
    usb_functions_text += "\n#if DOGH7_MOTOR1_CALIBRATION\n" + "\n".join(map(function, homing_functions)) + "\n#endif\n"
    usb_functions_text += "\n".join(map(function, usb_functions[8:]))
    (directory / "usb_motor_under_test.inc").write_text(generated + "\n" + usb_functions_text)
    motor_binary = directory / "test_usb_motor"
    subprocess.run([
        "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
        "-Wno-unused-variable", "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
        "-DDOGH7_HOST_TEST=1", "-DDOGH7_VL53L0X_ONLY_LOG=0",
        "-DDOGH7_ECHO_DEMO=0", "-I", str(ROOT / "tests/usb_mocks"),
        "-I", str(ROOT / "tests/mocks"), "-I", str(ROOT / "Core/Inc"),
        "-I", str(ROOT / "USB_DEVICE/App"), "-I", str(directory),
        str(ROOT / "tests/test_usb_motor.c"), str(ROOT / "Core/Src/usb_motor.c"),
        str(ROOT / "Core/Src/motor_command.c"), str(ROOT / "Core/Src/motion_log.c"),
        str(ROOT / "USB_DEVICE/App/usbd_cdc_if.c"),
        "-lm", "-o", str(motor_binary),
    ], check=True)
    subprocess.run([str(motor_binary)], check=True)

    # Verify actual frame scaling with and without the external 3:1 reducer.
    for gear in ("1.0f", "3.0f"):
        calibration_binary = directory / f"test_motor1_calibration_{gear}"
        subprocess.run([
            "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
            "-Wno-unused-variable", "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
            "-DDOGH7_HOST_TEST=1", "-DDOGH7_VL53L0X_ONLY_LOG=0",
            "-DDOGH7_ECHO_DEMO=0", "-DDOGH7_MOTOR1_CALIBRATION=1",
            f"-DMOTOR1_CALIBRATION_GEAR_RATIO={gear}",
            "-I", str(ROOT / "tests/usb_mocks"), "-I", str(ROOT / "tests/mocks"),
            "-I", str(ROOT / "Core/Inc"), "-I", str(ROOT / "USB_DEVICE/App"), "-I", str(directory),
            str(ROOT / "tests/test_motor1_calibration.c"), str(ROOT / "Core/Src/usb_motor.c"),
            str(ROOT / "Core/Src/motor_homing.c"),
            str(ROOT / "Core/Src/motor_command.c"), str(ROOT / "USB_DEVICE/App/usbd_cdc_if.c"),
            "-lm", "-o", str(calibration_binary),
        ], check=True)
        subprocess.run([str(calibration_binary)], check=True)

subprocess.run([sys.executable, "-B", str(ROOT / "tests/test_usb_motor_tool.py")], check=True)
subprocess.run([sys.executable, "-B", str(ROOT / "tests/test_motor1_torque_tool.py")], check=True)
subprocess.run([sys.executable, "-B", str(ROOT / "tests/test_motor1_control_tool.py")], check=True)
subprocess.run([sys.executable, "-B", str(ROOT / "tests/test_usb_leg_gait_tool.py")], check=True)
subprocess.run([sys.executable, "-B", str(ROOT / "tests/test_usb_dog_stand_tool.py")], check=True)
