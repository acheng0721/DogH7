#!/usr/bin/env python3
"""Visualize DogH7 right-rear leg cycloid gait in ROS 2 RViz2 with the real URDF/DAE model.

Uses the exact same kinematics and gait planner as tools/usb_leg_gait.py so the
3D RViz2 preview matches the trajectories sent to the STM32H7 hardware.

Run via:
  bash /home/acheng/STM32Code/DogH7/scripts/rviz_leg_gait.sh
or after `source /opt/ros/humble/setup.bash`:
  python3 -B /home/acheng/STM32Code/DogH7/tools/rviz_leg_gait.py
"""
import argparse
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import time
from typing import List, Optional
import xml.etree.ElementTree as ET

from leg_kinematics import (
    GaitParams,
    GaitPlan,
    RightRearLegGeometry,
    build_gait_plan,
)


DEFAULT_URDF_PATH = "/home/acheng/下载/local_mx1ozrav_2e7oty_urdf_dae/robot.urdf"

ALL_LEG_JOINTS = (
    "右前1_joint", "右前2_joint", "右前3_joint",
    "左前1_joint", "左前2_joint", "左前3_joint",
    "右后1_joint", "右后2_joint", "右后3_joint",
    "左后1_joint", "左后2_joint", "左后3_joint",
)


def prepare_sanitized_urdf(urdf_path: str, work_dir: Path, base_height_m: float) -> str:
    """Create a runtime URDF with ASCII mesh symlinks, fixed foot joints, and a ground world link."""
    src_urdf = Path(urdf_path).expanduser().resolve()
    if not src_urdf.is_file():
        raise FileNotFoundError(f"找不到 URDF 文件：{src_urdf}")
    src_meshes = src_urdf.parent / "meshes"
    if not src_meshes.is_dir():
        raise FileNotFoundError(f"找不到 meshes 目录：{src_meshes}")

    # Symlink meshes under an ASCII-only directory so Assimp/OGRE never trips on UTF-8 paths.
    mesh_link = work_dir / "meshes"
    if mesh_link.is_symlink() or mesh_link.exists():
        mesh_link.unlink()
    mesh_link.symlink_to(src_meshes)

    tree = ET.parse(src_urdf)
    root = tree.getroot()

    # Convert CAD-exported zero-axis foot revolute joints to fixed so feet stay attached to calves.
    for joint in root.findall("joint"):
        if joint.attrib.get("name", "").startswith("jiao"):
            joint.attrib["type"] = "fixed"

    for mesh in root.iter("mesh"):
        filename = mesh.attrib.get("filename", "")
        if filename.startswith("meshes/"):
            rel = filename[len("meshes/"):]
            mesh.attrib["filename"] = f"file://{mesh_link}/{rel}"

    # Add a ground-level world link so base_link stands above z=0 (and avoids KDL root inertia warning).
    world_link = ET.Element("link", {"name": "world"})
    world_joint = ET.Element("joint", {"name": "world_to_base", "type": "fixed"})
    ET.SubElement(world_joint, "parent", {"link": "world"})
    ET.SubElement(world_joint, "child", {"link": "base_link"})
    ET.SubElement(
        world_joint,
        "origin",
        {"xyz": f"0 0 {base_height_m:.5f}", "rpy": "0 0 0"},
    )
    root.insert(0, world_joint)
    root.insert(0, world_link)

    urdf_xml = ET.tostring(root, encoding="unicode")
    out_urdf = work_dir / "robot_sanitized.urdf"
    out_urdf.write_text('<?xml version="1.0" encoding="utf-8"?>\n' + urdf_xml, encoding="utf-8")
    return '<?xml version="1.0" encoding="utf-8"?>\n' + urdf_xml


def write_rsp_params_yaml(urdf_xml: str, work_dir: Path) -> Path:
    """Write robot_state_publisher parameters YAML containing robot_description."""
    indented = "\n".join("      " + line for line in urdf_xml.splitlines())
    content = (
        "robot_state_publisher:\n"
        "  ros__parameters:\n"
        "    publish_frequency: 60.0\n"
        "    robot_description: |\n"
        f"{indented}\n"
    )
    params_path = work_dir / "rsp_params.yaml"
    params_path.write_text(content, encoding="utf-8")
    return params_path


def write_rviz_config(work_dir: Path) -> Path:
    """Write a pre-configured RViz2 layout focused on the right-rear leg and its gait trajectory."""
    rviz_yaml = """Panels:
  - Class: rviz_common/Displays
    Name: Displays
  - Class: rviz_common/Views
    Name: Views
Visualization Manager:
  Class: ""
  Displays:
    - Alpha: 0.45
      Cell Size: 0.1
      Class: rviz_default_plugins/Grid
      Color: 160; 160; 164
      Enabled: true
      Line Style:
        Line Width: 0.029999999329447746
        Value: Lines
      Name: GroundGrid
      Normal Cell Count: 0
      Offset:
        X: 0
        Y: 0
        Z: 0
      Plane: XY
      Plane Cell Count: 20
      Reference Frame: <Fixed Frame>
      Value: true
    - Alpha: 1
      Class: rviz_default_plugins/RobotModel
      Collision Enabled: false
      Description File: ""
      Description Source: Topic
      Description Topic:
        Depth: 5
        Durability Policy: Transient Local
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /robot_description
      Enabled: true
      Mass Properties:
        Inertia: false
        Mass: false
      Name: RobotModel
      TF Prefix: ""
      Update Interval: 0
      Value: true
      Visual Enabled: true
    - Class: rviz_default_plugins/Marker
      Enabled: true
      Name: GaitTrajectory
      Namespaces:
        gait_path: true
        foot_target: true
      Topic:
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /gait_trajectory
      Value: true
    - Class: rviz_default_plugins/TF
      Enabled: false
      Frame Timeout: 15
      Frames:
        All Enabled: true
      Marker Scale: 0.15
      Name: TF
      Show Arrows: true
      Show Axes: true
      Show Names: false
      Update Interval: 0
      Value: false
  Enabled: true
  Global Options:
    Background Color: 38; 42; 50
    Fixed Frame: world
    Frame Rate: 30
  Name: root
  Tools:
    - Class: rviz_default_plugins/Interact
      Hide Inactive Objects: true
    - Class: rviz_default_plugins/MoveCamera
    - Class: rviz_default_plugins/Select
    - Class: rviz_default_plugins/FocusCamera
  Transformation:
    Current:
      Class: rviz_default_plugins/TF
  Value: true
  Views:
    Current:
      Class: rviz_default_plugins/Orbit
      Distance: 1.15
      Enable Stereo Rendering:
        Stereo Eye Separation: 0.05999999865889549
        Stereo Focal Distance: 1
        Swap Stereo Eyes: false
        Value: false
      Focal Point:
        X: -0.14
        Y: -0.05
        Z: 0.14
      Focal Shape Fixed Size: true
      Focal Shape Size: 0.05
      Invert Z Axis: false
      Name: Current View
      Near Clip Distance: 0.01
      Pitch: 0.28
      Target Frame: <Fixed Frame>
      Value: Orbit (rviz)
      Yaw: -2.25
    Saved: ~
Window Geometry:
  Displays:
    collapsed: false
  Height: 840
  Hide Left Dock: false
  Hide Right Dock: true
  Width: 1280
  X: 120
  Y: 80
"""
    cfg_path = work_dir / "gait_view.rviz"
    cfg_path.write_text(rviz_yaml, encoding="utf-8")
    return cfg_path


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="在 ROS 2 RViz2 中加载 URDF 模型并实时播放右后腿摆线步态"
    )
    parser.add_argument("--urdf", default=DEFAULT_URDF_PATH, help=f"URDF 文件路径（默认 {DEFAULT_URDF_PATH}）")
    parser.add_argument("--gait-mode", choices=("ellipse", "cycloid"), default="ellipse", help="步态轨迹模式：ellipse（默认，连续无停顿）或 cycloid")
    parser.add_argument("--period", type=float, default=None, help="单个步态周期秒数（ellipse 默认 2.0 s，cycloid 默认 3.0 s）")
    parser.add_argument("--stride-mm", type=float, default=80.0, help="前后步长 mm（默认 80 mm）")
    parser.add_argument("--height-mm", type=float, default=40.0, help="摆动相抬腿高度 mm（默认 40 mm）")
    parser.add_argument("--stand-x-mm", type=float, default=0.0, help="站立中心 X 坐标 mm（默认 0 mm）")
    parser.add_argument("--stand-z-mm", type=float, default=-250.0, help="站立足端 Z 高度 mm（默认 -250 mm）")
    parser.add_argument("--stride-y-mm", type=float, default=0.0, help="左右侧向步长 mm（默认 0 mm）")
    parser.add_argument("--stand-y-offset-mm", type=float, default=0.0, help="侧向偏移 mm（默认 0 mm）")
    parser.add_argument("--swing-ratio", type=float, default=0.5, help="摆动相占空比（默认 0.5）")
    parser.add_argument("--stance-profile", choices=("linear", "smooth"), default="smooth", help="支撑相曲线（默认 smooth）")
    parser.add_argument("--rate", type=float, default=50.0, help="发布频率 Hz（默认 50 Hz）")
    parser.add_argument("--speed-scale", type=float, default=1.0, help="仅影响 RViz 播放快慢的倍率（默认 1.0）")
    parser.add_argument("--knee-zero-urdf-deg", type=float, default=60.0, help="实机膝关节 0° 对应 URDF 右后3_joint 角度（默认 +60°）")
    parser.add_argument("--roll-sign", type=int, choices=(-1, 1), default=1, help="侧摆轴相对 URDF 右后1_joint 的符号（默认 +1）")
    parser.add_argument("--others-pose", choices=("stand", "zero"), default="stand", help="其余三条腿的姿态：stand（站立姿态）或 zero（URDF 零位）")
    parser.add_argument("--no-rviz", action="store_true", help="仅启动 robot_state_publisher 和步态话题，不打开 RViz2 窗口")
    parser.add_argument("--duration", type=float, default=0.0, help="运行秒数后自动退出；0 表示持续运行直到关闭窗口或 Ctrl+C")
    return parser


def run_ros_viewer(
    plan: GaitPlan,
    urdf_path: str,
    others_pose: str,
    speed_scale: float,
    launch_rviz: bool,
    duration_s: float,
) -> int:
    try:
        import rclpy
        from rclpy.node import Node
        from geometry_msgs.msg import Point
        from sensor_msgs.msg import JointState
        from visualization_msgs.msg import Marker
    except ImportError as exc:
        print(
            f"无法导入 ROS 2 Python 模块 ({exc})。\n"
            "请先执行 `source /opt/ros/humble/setup.bash`，或直接运行：\n"
            "  bash /home/acheng/STM32Code/DogH7/scripts/rviz_leg_gait.sh",
            file=sys.stderr,
        )
        return 2

    work_dir = Path(tempfile.mkdtemp(prefix="dogh7_rviz_"))
    procs: List[subprocess.Popen] = []
    geom = plan.geometry
    base_height_m = -plan.params.stand_z_m + geom.foot_radius_m

    try:
        urdf_xml = prepare_sanitized_urdf(urdf_path, work_dir, base_height_m=base_height_m)
        rsp_params = write_rsp_params_yaml(urdf_xml, work_dir)
        rviz_cfg = write_rviz_config(work_dir)

        rsp_bin = Path("/opt/ros/humble/lib/robot_state_publisher/robot_state_publisher")
        rsp_cmd = (
            [str(rsp_bin), "--ros-args", "--params-file", str(rsp_params)]
            if rsp_bin.is_file()
            else [
                "ros2", "run", "robot_state_publisher", "robot_state_publisher",
                "--ros-args", "--params-file", str(rsp_params),
            ]
        )
        rsp_proc = subprocess.Popen(
            rsp_cmd,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.PIPE,
            start_new_session=True,
        )
        procs.append(rsp_proc)

        rviz_proc: Optional[subprocess.Popen] = None
        if launch_rviz:
            rviz_proc = subprocess.Popen(
                ["rviz2", "-d", str(rviz_cfg)],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
            )
            procs.append(rviz_proc)

        w0 = plan.waypoints[0]
        print("=== ROS 2 RViz2 右后腿单腿步态可视化 ===", flush=True)
        print(
            f"步态参数: stride={plan.params.stride_x_m*1000:.0f} mm, "
            f"height={plan.params.step_height_m*1000:.0f} mm, "
            f"stand_z={plan.params.stand_z_m*1000:.0f} mm, period={plan.params.period_s:.2f} s",
            flush=True,
        )
        print(
            f"DogH7 对应角范围: 膝=[{plan.knee_range_deg[0]:.1f}°, {plan.knee_range_deg[1]:.1f}°], "
            f"大腿=[{plan.hip_pitch_range_deg[0]:.1f}°, {plan.hip_pitch_range_deg[1]:.1f}°], "
            f"v膝_max={plan.max_vel_rad_s[0]:.3f} rad/s",
            flush=True,
        )
        if launch_rviz:
            print("已启动 robot_state_publisher 与 RViz2；关闭 RViz2 窗口或按 Ctrl+C 退出。", flush=True)

        # Compute URDF joint angles (rad) for the other 3 legs.
        if others_pose == "stand":
            other_q1 = 0.0
            other_q2 = math.radians(-w0.hip_pitch_deg)
            other_q3 = math.radians(geom.knee_zero_urdf_deg - w0.knee_deg)
        else:
            other_q1 = other_q2 = other_q3 = 0.0

        # Pre-compute the closed 3D trajectory loop in base_link frame at the right-rear foot.
        path_points = []
        for w in list(plan.waypoints) + [plan.waypoints[0]]:
            pt = Point()
            pt.x = geom.hip2_x_in_base_m + w.x_m
            pt.y = geom.hip1_y_in_base_m + w.y_m
            pt.z = w.z_m
            path_points.append(pt)

        rclpy.init()
        node = Node("dogh7_single_leg_gait_rviz")
        joint_pub = node.create_publisher(JointState, "/joint_states", 10)
        marker_pub = node.create_publisher(Marker, "/gait_trajectory", 10)

        t_start = time.monotonic()
        period_eff = plan.params.period_s / speed_scale
        n_steps = len(plan.waypoints)
        last_path_pub = 0.0
        stop_requested = False

        def _handle_sig(_signum, _frame):
            nonlocal stop_requested
            stop_requested = True

        signal.signal(signal.SIGINT, _handle_sig)
        signal.signal(signal.SIGTERM, _handle_sig)

        try:
            while rclpy.ok() and not stop_requested:
                now_mono = time.monotonic()
                elapsed = now_mono - t_start
                if duration_s > 0.0 and elapsed >= duration_s:
                    break
                if rviz_proc is not None and rviz_proc.poll() is not None:
                    print("RViz2 窗口已关闭，退出。", flush=True)
                    break
                if rsp_proc.poll() is not None:
                    err_text = rsp_proc.stderr.read().decode("utf-8", errors="replace") if rsp_proc.stderr else ""
                    raise RuntimeError(f"robot_state_publisher 异常退出：{err_text.strip()}")

                phase = (elapsed / period_eff) % 1.0
                idx = int(phase * n_steps) % n_steps
                w = plan.waypoints[idx]

                q1_rr = math.radians(geom.roll_sign * w.hip_roll_deg)
                q2_rr = math.radians(-w.hip_pitch_deg)
                q3_rr = math.radians(geom.knee_zero_urdf_deg - w.knee_deg)

                stamp = node.get_clock().now().to_msg()
                js = JointState()
                js.header.stamp = stamp
                js.name = list(ALL_LEG_JOINTS)
                # Order: 右前(0..2), 左前(3..5), 右后(6..8), 左后(9..11)
                js.position = [
                    other_q1, other_q2, other_q3,
                    other_q1, other_q2, other_q3,
                    q1_rr, q2_rr, q3_rr,
                    other_q1, other_q2, other_q3,
                ]
                joint_pub.publish(js)

                dot = Marker()
                dot.header.frame_id = "base_link"
                dot.header.stamp = stamp
                dot.ns = "foot_target"
                dot.id = 1
                dot.type = Marker.SPHERE
                dot.action = Marker.ADD
                dot.pose.position.x = geom.hip2_x_in_base_m + w.x_m
                dot.pose.position.y = geom.hip1_y_in_base_m + w.y_m
                dot.pose.position.z = w.z_m
                dot.pose.orientation.w = 1.0
                dot.scale.x = dot.scale.y = dot.scale.z = 0.028
                dot.color.r = 1.0
                dot.color.g = 0.25
                dot.color.b = 0.2
                dot.color.a = 0.95
                marker_pub.publish(dot)

                if now_mono - last_path_pub >= 0.5:
                    line = Marker()
                    line.header.frame_id = "base_link"
                    line.header.stamp = stamp
                    line.ns = "gait_path"
                    line.id = 0
                    line.type = Marker.LINE_STRIP
                    line.action = Marker.ADD
                    line.pose.orientation.w = 1.0
                    line.scale.x = 0.006
                    line.color.r = 0.1
                    line.color.g = 0.85
                    line.color.b = 1.0
                    line.color.a = 0.9
                    line.points = path_points
                    marker_pub.publish(line)
                    last_path_pub = now_mono

                rclpy.spin_once(node, timeout_sec=0.0)
                time.sleep(max(0.002, plan.dt_s))
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        return 0
    finally:
        for proc in reversed(procs):
            if proc.poll() is None:
                try:
                    os.killpg(proc.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
        for proc in reversed(procs):
            if proc.poll() is None:
                try:
                    proc.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(proc.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
        shutil.rmtree(work_dir, ignore_errors=True)


def main(argv: Optional[List[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)

    if not (math.isfinite(args.speed_scale) and 0.1 <= args.speed_scale <= 5.0):
        parser.error("--speed-scale 必须在 [0.1, 5.0] 范围内")

    geom = RightRearLegGeometry(
        knee_zero_urdf_deg=args.knee_zero_urdf_deg,
        roll_sign=float(args.roll_sign),
    )
    period_s = args.period if args.period is not None else (2.0 if args.gait_mode == "ellipse" else 3.0)
    params = GaitParams(
        stand_x_m=args.stand_x_mm / 1000.0,
        stand_y_offset_m=args.stand_y_offset_mm / 1000.0,
        stand_z_m=args.stand_z_mm / 1000.0,
        stride_x_m=args.stride_mm / 1000.0,
        stride_y_m=args.stride_y_mm / 1000.0,
        step_height_m=args.height_mm / 1000.0,
        period_s=period_s,
        swing_ratio=args.swing_ratio,
        gait_mode=args.gait_mode,
        stance_profile=args.stance_profile,
    )

    try:
        plan = build_gait_plan(params=params, geom=geom, rate_hz=args.rate)
    except ValueError as err:
        print(f"步态规划校验失败：{err}", file=sys.stderr)
        return 2

    return run_ros_viewer(
        plan=plan,
        urdf_path=args.urdf,
        others_pose=args.others_pose,
        speed_scale=args.speed_scale,
        launch_rviz=not args.no_rviz,
        duration_s=args.duration,
    )


if __name__ == "__main__":
    sys.exit(main())
