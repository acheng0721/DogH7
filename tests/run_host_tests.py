#!/usr/bin/env python3
"""Run host-side unit tests directly against modular Drivers, Middleware and App sources."""
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]

COMMON_INCLUDES = [
    "-I", str(ROOT / "BSP/Inc"),
    "-I", str(ROOT / "Drivers/Devices/Inc"),
    "-I", str(ROOT / "Middleware/Inc"),
    "-I", str(ROOT / "App/Inc"),
]

APP_CORE_SOURCES = [
    str(ROOT / "Drivers/Devices/Src/motor_motorevo.c"),
    str(ROOT / "Drivers/Devices/Src/motor_mock.c"),
    str(ROOT / "Middleware/Src/log.c"),
    str(ROOT / "Middleware/Src/motor_command.c"),
    str(ROOT / "Middleware/Src/safety_monitor.c"),
    str(ROOT / "Middleware/Src/telemetry_fmt.c"),
    str(ROOT / "App/Src/dog_config.c"),
    str(ROOT / "App/Src/dog_fsm.c"),
    str(ROOT / "App/Src/dog_controller.c"),
    str(ROOT / "App/Src/dog_telemetry.c"),
]

COMMON_CFLAGS = [
    "cc", "-std=c11", "-Wall", "-Wextra", "-Werror",
    "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
]


def compile_and_run(directory, name, sources, extra_flags=None, extra_includes=None, link_math=True):
    binary = directory / name
    cmd = list(COMMON_CFLAGS)
    if extra_flags:
        cmd.extend(extra_flags)
    if extra_includes:
        cmd.extend(extra_includes)
    cmd.extend(COMMON_INCLUDES)
    cmd.extend(sources)
    if link_math:
        cmd.append("-lm")
    cmd.extend(["-o", str(binary)])
    subprocess.run(cmd, check=True)
    subprocess.run([str(binary)], check=True)


with tempfile.TemporaryDirectory(prefix="dogh7-host-tests-") as tmp:
    directory = Path(tmp)

    compile_and_run(
        directory, "test_motor_homing",
        [str(ROOT / "tests/test_motor_homing.c"), str(ROOT / "Middleware/Src/motor_homing.c")],
    )

    compile_and_run(
        directory, "test_vl53l0x",
        [str(ROOT / "tests/test_vl53l0x.c"), str(ROOT / "Drivers/Devices/Src/vl53l0x.c")],
        link_math=False,
    )

    compile_and_run(
        directory, "test_wt_imu_protocol",
        [str(ROOT / "tests/test_wt_imu_protocol.c"), str(ROOT / "Middleware/Src/wt_imu_protocol.c")],
    )

    compile_and_run(
        directory, "test_motion_log",
        [str(ROOT / "tests/test_motion_log.c"), str(ROOT / "Middleware/Src/motion_log.c")],
    )

    compile_and_run(
        directory, "test_motor_control",
        [str(ROOT / "tests/test_motor_control.c"), str(ROOT / "Middleware/Src/motion_log.c")]
        + APP_CORE_SOURCES,
        extra_flags=["-DDOGH7_VL53L0X_ONLY_LOG=0"],
    )

    compile_and_run(
        directory, "test_position_reference",
        [str(ROOT / "tests/test_position_reference.c"), str(ROOT / "Middleware/Src/motor_homing.c")]
        + APP_CORE_SOURCES,
        extra_flags=["-DDOGH7_VL53L0X_ONLY_LOG=0", "-DDOGH7_MOTOR1_CALIBRATION=1"],
    )

    compile_and_run(
        directory, "test_position_speed",
        [str(ROOT / "tests/test_position_speed.c"), str(ROOT / "Middleware/Src/motion_log.c")]
        + APP_CORE_SOURCES,
        extra_flags=["-DDOGH7_VL53L0X_ONLY_LOG=0"],
    )

    compile_and_run(
        directory, "test_usb_echo",
        [
            str(ROOT / "tests/test_usb_echo.c"),
            str(ROOT / "BSP/Src/usb_echo_demo.c"),
            str(ROOT / "USB_DEVICE/App/usbd_cdc_if.c"),
        ],
        extra_flags=["-DDOGH7_ECHO_DEMO=1"],
        extra_includes=["-I", str(ROOT / "tests/usb_mocks"), "-I", str(ROOT / "USB_DEVICE/App")],
        link_math=False,
    )

    compile_and_run(
        directory, "test_usb_motor",
        [
            str(ROOT / "tests/test_usb_motor.c"),
            str(ROOT / "BSP/Src/usb_motor.c"),
            str(ROOT / "USB_DEVICE/App/usbd_cdc_if.c"),
            str(ROOT / "Middleware/Src/motion_log.c"),
        ] + APP_CORE_SOURCES,
        extra_flags=["-DDOGH7_VL53L0X_ONLY_LOG=0", "-DDOGH7_ECHO_DEMO=0"],
        extra_includes=["-I", str(ROOT / "tests/usb_mocks"), "-I", str(ROOT / "USB_DEVICE/App")],
    )

    # Verify actual frame scaling with and without the external 3:1 reducer.
    for gear in ("1.0f", "3.0f"):
        compile_and_run(
            directory, f"test_motor1_calibration_{gear}",
            [
                str(ROOT / "tests/test_motor1_calibration.c"),
                str(ROOT / "BSP/Src/usb_motor.c"),
                str(ROOT / "USB_DEVICE/App/usbd_cdc_if.c"),
                str(ROOT / "Middleware/Src/motor_homing.c"),
            ] + APP_CORE_SOURCES,
            extra_flags=[
                "-DDOGH7_VL53L0X_ONLY_LOG=0",
                "-DDOGH7_ECHO_DEMO=0",
                "-DDOGH7_MOTOR1_CALIBRATION=1",
                f"-DMOTOR1_CALIBRATION_GEAR_RATIO={gear}",
            ],
            extra_includes=["-I", str(ROOT / "tests/usb_mocks"), "-I", str(ROOT / "USB_DEVICE/App")],
        )

    # Pure App/ + Middleware/ + MotorMock end-to-end state machine test (zero HAL/USB mocks).
    compile_and_run(
        directory, "test_dog_fsm_mock",
        [str(ROOT / "tests/test_dog_fsm_mock.c"), str(ROOT / "Middleware/Src/motion_log.c")]
        + APP_CORE_SOURCES,
        extra_flags=["-DDOGH7_VL53L0X_ONLY_LOG=0"],
    )

subprocess.run([sys.executable, "-B", str(ROOT / "tests/test_usb_motor_tool.py")], check=True)
subprocess.run([sys.executable, "-B", str(ROOT / "tests/test_motor1_torque_tool.py")], check=True)
subprocess.run([sys.executable, "-B", str(ROOT / "tests/test_motor1_control_tool.py")], check=True)
subprocess.run([sys.executable, "-B", str(ROOT / "tests/test_usb_leg_gait_tool.py")], check=True)
subprocess.run([sys.executable, "-B", str(ROOT / "tests/test_usb_dog_stand_tool.py")], check=True)
