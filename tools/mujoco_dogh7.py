#!/usr/bin/env python3
"""MuJoCo physics simulator for DogH7 omnidirectional locomotion.

Automatically builds an accurate MuJoCo MJCF model from DogH7's robot.urdf
(including exact link masses, inertias, CAD colors, STL meshes, missing DAE->STL
conversion, fixed foot joints, CAD foot ground contacts, 12 real-hardware
torque actuators, and a body-mounted IMU sensor), then drives the robot using
the same 12-axis MIT PD law and OmniGaitController that targets real hardware.

Usage examples:
  # Interactive 3D viewer with keyboard omni control (default):
  ./scripts/run_mujoco_sim.sh

  # Interactive 3D viewer running automatic omnidirectional showcase demo:
  ./scripts/run_mujoco_sim.sh --demo

  # Fixed velocity command in 3D viewer (e.g. diagonal walk + turn):
  ./scripts/run_mujoco_sim.sh --vx 0.25 --vy 0.10 --wz 0.30

  # Fast headless verification (prints achieved velocities, IMU tilt, motor torques):
  ./scripts/run_mujoco_sim.sh --headless --demo
"""
import argparse
import ctypes
import ctypes.util
import hashlib
import math
import os
from pathlib import Path
import struct
import sys
import threading
import time
from typing import Dict, List, Optional, Set, Tuple
import xml.etree.ElementTree as ET

import numpy as np

try:
    import mujoco
    import mujoco.viewer
except ImportError as exc:
    raise SystemExit(
        "未找到 mujoco Python 包。请使用 ./scripts/run_mujoco_sim.sh 启动，"
        "或在当前 Python 环境中安装 mujoco。"
    ) from exc

SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from tools.leg_kinematics import MOTOR_POSITION_LIMITS_DEG, RightRearLegGeometry
from tools.omni_gait_controller import (
    LEG_ORDER,
    BACKWARD_M_S,
    WALK_X_M_S,
    WALK_Y_M_S,
    TURN_RAD_S,
    LEG_SPECS,
    ImuState,
    OmniGaitConfig,
    OmniGaitController,
    OmniVelocityCmd,
)

DEFAULT_URDF_PATH = "/home/acheng/下载/local_mx1ozrav_2e7oty_urdf_dae/robot.urdf"
DEFAULT_CACHE_DIR = REPO_ROOT / "build" / "mujoco_cache"

# Map URDF Chinese joint names -> clean ASCII MuJoCo joint names, leg, joint slot (0=knee, 1=pitch, 2=roll).
URDF_JOINT_MAP: Dict[str, Tuple[str, str, int]] = {
    "左前1_joint": ("fl_hip_roll", "FL", 2),
    "左前2_joint": ("fl_hip_pitch", "FL", 1),
    "左前3_joint": ("fl_knee", "FL", 0),
    "右前1_joint": ("fr_hip_roll", "FR", 2),
    "右前2_joint": ("fr_hip_pitch", "FR", 1),
    "右前3_joint": ("fr_knee", "FR", 0),
    "左后1_joint": ("rl_hip_roll", "RL", 2),
    "左后2_joint": ("rl_hip_pitch", "RL", 1),
    "左后3_joint": ("rl_knee", "RL", 0),
    "右后1_joint": ("rr_hip_roll", "RR", 2),
    "右后2_joint": ("rr_hip_pitch", "RR", 1),
    "右后3_joint": ("rr_knee", "RR", 0),
}

FOOT_LINK_TO_LEG: Dict[str, str] = {
    "jiaozq": "FL",
    "jiaoyq": "FR",
    "jiaozh": "RL",
    "jiaoyh": "RR",
}

# Hardware-matched joint-side torque limits (Nm):
#   Knee (3:1): 11.5 Nm motor * 3 = 34.5 Nm joint-side
#   Hip pitch (1:1): 28.0 Nm
#   Hip roll  (1:1): 18.0 Nm
JOINT_TORQUE_LIMIT_NM: Tuple[float, float, float] = (34.5, 28.0, 18.0)
JOINT_GEAR_RATIOS: Tuple[float, float, float] = (3.0, 1.0, 1.0)
# Real-hardware-safe pure MIT PD gains (joint-side Nm/rad and Nm/(rad/s), V_ref = 0):
#   Knee (3:1):  joint Kp=175.5, Kd=4.95  <=> STM32 motor-side MOTOR1_MIT_KP=19.5, MOTOR1_MIT_KD=0.55
#   Thigh (1:1): joint Kp=90,  Kd=4.0  <=> STM32 motor-side MOTOR2_MIT_KP=90.0, MOTOR2_MIT_KD=4.0
#   Hip (1:1):   joint Kp=90,  Kd=4.0  <=> STM32 motor-side MOTOR3_MIT_KP=90.0, MOTOR3_MIT_KD=4.0
DEFAULT_MIT_KP: Tuple[float, float, float] = (175.5, 90.0, 90.0)
DEFAULT_MIT_KD: Tuple[float, float, float] = (4.95, 4.0, 4.0)
# Soft-damping passive descent gains (joint-side Nm/(rad/s)):
#   Knee (3:1):  joint Kd=6.3  <=> STM32 motor-side Kd_damp=0.70
#   Thigh (1:1): joint Kd=4.5  <=> STM32 motor-side Kd_damp=4.50
#   Hip (1:1):   joint Kd=4.0  <=> STM32 motor-side Kd_damp=4.00
DEFAULT_DAMP_KD: Tuple[float, float, float] = (6.3, 4.5, 4.0)


def _rpy_to_matrix(r: float, p: float, y: float) -> np.ndarray:
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def _matrix_to_quat_wxyz(mat: np.ndarray) -> Tuple[float, float, float, float]:
    """Convert 3x3 rotation matrix to unit quaternion (w, x, y, z) for MuJoCo."""
    tr = float(mat[0, 0] + mat[1, 1] + mat[2, 2])
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (mat[2, 1] - mat[1, 2]) / s
        y = (mat[0, 2] - mat[2, 0]) / s
        z = (mat[1, 0] - mat[0, 1]) / s
    elif mat[0, 0] > mat[1, 1] and mat[0, 0] > mat[2, 2]:
        s = math.sqrt(1.0 + mat[0, 0] - mat[1, 1] - mat[2, 2]) * 2.0
        w = (mat[2, 1] - mat[1, 2]) / s
        x = 0.25 * s
        y = (mat[0, 1] + mat[1, 0]) / s
        z = (mat[0, 2] + mat[2, 0]) / s
    elif mat[1, 1] > mat[2, 2]:
        s = math.sqrt(1.0 + mat[1, 1] - mat[0, 0] - mat[2, 2]) * 2.0
        w = (mat[0, 2] - mat[2, 0]) / s
        x = (mat[0, 1] + mat[1, 0]) / s
        y = 0.25 * s
        z = (mat[1, 2] + mat[2, 1]) / s
    else:
        s = math.sqrt(1.0 + mat[2, 2] - mat[0, 0] - mat[1, 1]) * 2.0
        w = (mat[1, 0] - mat[0, 1]) / s
        x = (mat[0, 2] + mat[2, 0]) / s
        y = (mat[1, 2] + mat[2, 1]) / s
        z = 0.25 * s
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    return (w / norm, x / norm, y / norm, z / norm)


def _quat_wxyz_to_euler_xyz(q: np.ndarray) -> Tuple[float, float, float]:
    """Convert unit quaternion (w, x, y, z) to intrinsic ZYX (roll, pitch, yaw) [rad]."""
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return (roll, pitch, yaw)


def _extract_dae_rgba(dae_path: Path) -> Tuple[float, float, float, float]:
    """Extract diffuse RGBA color from a Collada .dae file."""
    default_rgba = (0.55, 0.58, 0.62, 1.0)
    if not dae_path.is_file():
        return default_rgba
    try:
        root = ET.parse(dae_path).getroot()
        for elem in root.iter():
            if elem.tag.endswith("diffuse"):
                for child in elem:
                    if child.tag.endswith("color") and child.text:
                        vals = [float(v) for v in child.text.strip().split()]
                        if len(vals) >= 3:
                            a = vals[3] if len(vals) >= 4 else 1.0
                            return (vals[0], vals[1], vals[2], a)
    except Exception:
        pass
    return default_rgba


def _convert_dae_to_stl(dae_path: Path, stl_out: Path) -> None:
    """Convert a simple Collada .dae triangle mesh into a binary STL file."""
    if stl_out.is_file() and stl_out.stat().st_mtime >= dae_path.stat().st_mtime:
        return
    root = ET.parse(dae_path).getroot()
    positions: Optional[np.ndarray] = None
    triangles_list: List[Tuple[int, int, int]] = []

    for geom in root.iter():
        if not geom.tag.endswith("mesh"):
            continue
        sources: Dict[str, np.ndarray] = {}
        for src in geom:
            if src.tag.endswith("source"):
                sid = src.attrib.get("id", "")
                for ch in src:
                    if ch.tag.endswith("float_array") and ch.text:
                        arr = np.fromstring(ch.text.strip(), sep=" ", dtype=np.float32)
                        sources[sid] = arr.reshape(-1, 3)
        pos_id = None
        for ch in geom:
            if ch.tag.endswith("vertices"):
                for inp in ch:
                    if inp.tag.endswith("input") and inp.attrib.get("semantic") == "POSITION":
                        pos_id = inp.attrib.get("source", "").lstrip("#")
        if pos_id and pos_id in sources:
            positions = sources[pos_id]
        elif "position" in sources:
            positions = sources["position"]
        if positions is None:
            continue

        for tri in geom:
            if not tri.tag.endswith("triangles"):
                continue
            max_offset = 0
            vert_offset = 0
            p_elem = None
            for ch in tri:
                if ch.tag.endswith("input"):
                    off = int(ch.attrib.get("offset", "0"))
                    max_offset = max(max_offset, off)
                    if ch.attrib.get("semantic") == "VERTEX":
                        vert_offset = off
                elif ch.tag.endswith("p"):
                    p_elem = ch
            if p_elem is None or not p_elem.text:
                continue
            stride = max_offset + 1
            idx = [int(v) for v in p_elem.text.strip().split()]
            n_verts = len(idx) // stride
            for i in range(0, n_verts - 2, 3):
                v0 = idx[(i + 0) * stride + vert_offset]
                v1 = idx[(i + 1) * stride + vert_offset]
                v2 = idx[(i + 2) * stride + vert_offset]
                triangles_list.append((v0, v1, v2))

    if positions is None or not triangles_list:
        raise RuntimeError(f"无法从 {dae_path} 解析三角形网格")

    stl_out.parent.mkdir(parents=True, exist_ok=True)
    with open(stl_out, "wb") as f:
        f.write(b"DogH7 DAE->STL auto-converted" + b"\x00" * (80 - 29))
        f.write(struct.pack("<I", len(triangles_list)))
        for v0, v1, v2 in triangles_list:
            p0, p1, p2 = positions[v0], positions[v1], positions[v2]
            normal = np.cross(p1 - p0, p2 - p0)
            norm = float(np.linalg.norm(normal))
            if norm > 1e-12:
                normal = normal / norm
            else:
                normal = np.array([0.0, 0.0, 1.0], dtype=np.float32)
            f.write(
                struct.pack(
                    "<12fH",
                    float(normal[0]), float(normal[1]), float(normal[2]),
                    float(p0[0]), float(p0[1]), float(p0[2]),
                    float(p1[0]), float(p1[1]), float(p1[2]),
                    float(p2[0]), float(p2[1]), float(p2[2]),
                    0,
                )
            )


def build_mjcf_from_urdf(
    urdf_path: str = DEFAULT_URDF_PATH,
    cache_dir: Path = DEFAULT_CACHE_DIR,
    geom: RightRearLegGeometry = RightRearLegGeometry(),
    foot_model: str = "mesh",
) -> Path:
    """Convert DogH7 robot.urdf into a clean physics-ready MuJoCo MJCF file."""
    src_urdf = Path(urdf_path).expanduser().resolve()
    if not src_urdf.is_file():
        raise FileNotFoundError(f"找不到 URDF 文件：{src_urdf}")
    src_dir = src_urdf.parent
    cache_dir.mkdir(parents=True, exist_ok=True)
    gen_mesh_dir = cache_dir / "converted_stl"
    gen_mesh_dir.mkdir(parents=True, exist_ok=True)

    tree = ET.parse(src_urdf)
    root = tree.getroot()
    links = {el.attrib["name"]: el for el in root.findall("link")}
    joints = list(root.findall("joint"))

    # Build parent -> [(joint_elem, child_link_name)] adjacency and compute exact base-frame transforms at q=0.
    children_of: Dict[str, List[Tuple[ET.Element, str]]] = {name: [] for name in links}
    parent_joint: Dict[str, ET.Element] = {}
    for j in joints:
        p = j.find("parent").attrib["link"]
        c = j.find("child").attrib["link"]
        children_of[p].append((j, c))
        parent_joint[c] = j

    t_in_base: Dict[str, np.ndarray] = {"base_link": np.eye(4)}

    def get_t_base(link_name: str) -> np.ndarray:
        if link_name in t_in_base:
            return t_in_base[link_name]
        j = parent_joint[link_name]
        p_name = j.find("parent").attrib["link"]
        orig = j.find("origin")
        xyz = [float(x) for x in orig.attrib.get("xyz", "0 0 0").split()] if orig is not None else [0.0, 0.0, 0.0]
        rpy = [float(x) for x in orig.attrib.get("rpy", "0 0 0").split()] if orig is not None else [0.0, 0.0, 0.0]
        t_local = np.eye(4)
        t_local[:3, :3] = _rpy_to_matrix(*rpy)
        t_local[:3, 3] = xyz
        t_in_base[link_name] = get_t_base(p_name) @ t_local
        return t_in_base[link_name]

    for lname in links:
        get_t_base(lname)

    # Collect mesh assets and build MJCF XML.
    mesh_assets: Dict[str, Tuple[str, str]] = {}  # mesh_name -> (abs_file_path, scale_str)
    rgba_cache: Dict[str, Tuple[float, float, float, float]] = {}

    def register_visual_mesh(dae_rel: str) -> Tuple[str, Tuple[float, float, float, float]]:
        dae_abs = src_dir / dae_rel
        if dae_rel not in rgba_cache:
            rgba_cache[dae_rel] = _extract_dae_rgba(dae_abs)
        stl_rel = dae_rel[:-4] + ".stl" if dae_rel.lower().endswith(".dae") else dae_rel
        stl_abs = src_dir / stl_rel
        if stl_abs.is_file():
            file_to_use = stl_abs
        else:
            file_to_use = gen_mesh_dir / (Path(dae_rel).stem + ".stl")
            _convert_dae_to_stl(dae_abs, file_to_use)
        mesh_name = "m_" + hashlib.md5(str(file_to_use).encode("utf-8")).hexdigest()[:12]
        mesh_assets[mesh_name] = (str(file_to_use), "0.001 0.001 0.001")
        return mesh_name, rgba_cache[dae_rel]

    mj = ET.Element("mujoco", {"model": "dogh7"})
    ET.SubElement(mj, "compiler", {"angle": "radian", "autolimits": "true"})
    ET.SubElement(
        mj,
        "option",
        {
            "timestep": "0.002",
            "gravity": "0 0 -9.81",
            "integrator": "implicitfast",
            "cone": "pyramidal",
            "iterations": "50",
        },
    )

    visual = ET.SubElement(mj, "visual")
    ET.SubElement(visual, "headlight", {"diffuse": "0.65 0.65 0.65", "ambient": "0.35 0.35 0.35", "specular": "0.1 0.1 0.1"})
    ET.SubElement(visual, "global", {"offwidth": "1280", "offheight": "720"})
    ET.SubElement(visual, "map", {"znear": "0.02", "zfar": "30"})

    asset = ET.SubElement(mj, "asset")
    ET.SubElement(
        asset,
        "texture",
        {
            "name": "skybox",
            "type": "skybox",
            "builtin": "gradient",
            "rgb1": "0.45 0.62 0.82",
            "rgb2": "0.10 0.16 0.24",
            "width": "512",
            "height": "512",
        },
    )
    ET.SubElement(
        asset,
        "texture",
        {
            "name": "grid_tex",
            "type": "2d",
            "builtin": "checker",
            "rgb1": "0.22 0.26 0.30",
            "rgb2": "0.28 0.32 0.37",
            "mark": "edge",
            "markrgb": "0.42 0.48 0.54",
            "width": "512",
            "height": "512",
        },
    )
    ET.SubElement(
        asset,
        "material",
        {
            "name": "floor_mat",
            "texture": "grid_tex",
            "texrepeat": "24 24",
            "texuniform": "true",
            "reflectance": "0.08",
        },
    )

    worldbody = ET.SubElement(mj, "worldbody")
    ET.SubElement(
        worldbody,
        "light",
        {"name": "sun", "pos": "2 -2 5", "dir": "-0.3 0.3 -1", "directional": "true", "diffuse": "0.85 0.85 0.85"},
    )
    ET.SubElement(
        worldbody,
        "geom",
        {
            "name": "floor",
            "type": "plane",
            "size": "25 25 0.1",
            "material": "floor_mat",
            "friction": "1.0 0.005 0.0001",
            "solref": "0.015 1.0",
            "contype": "1",
            "conaffinity": "1",
        },
    )

    # Coordinate origin axes marker on the floor so omni motion is visually super clear.
    ET.SubElement(worldbody, "geom", {"name": "axis_x", "type": "capsule", "fromto": "0 0 0.002 0.6 0 0.002", "size": "0.008", "rgba": "0.9 0.2 0.2 0.8", "contype": "0", "conaffinity": "0"})
    ET.SubElement(worldbody, "geom", {"name": "axis_y", "type": "capsule", "fromto": "0 0 0.002 0 0.6 0.002", "size": "0.008", "rgba": "0.2 0.85 0.2 0.8", "contype": "0", "conaffinity": "0"})

    actuators = ET.SubElement(mj, "actuator")
    sensors = ET.SubElement(mj, "sensor")

    link_ascii_index: Dict[str, str] = {"base_link": "base_link"}

    def ascii_body_name(link_name: str) -> str:
        if link_name in link_ascii_index:
            return link_ascii_index[link_name]
        if link_name in FOOT_LINK_TO_LEG:
            name = f"foot_{FOOT_LINK_TO_LEG[link_name].lower()}"
        elif link_name in parent_joint and parent_joint[link_name].attrib["name"] in URDF_JOINT_MAP:
            j_ascii, _, _ = URDF_JOINT_MAP[parent_joint[link_name].attrib["name"]]
            name = f"body_{j_ascii}"
        else:
            name = f"body_{len(link_ascii_index)}"
        link_ascii_index[link_name] = name
        return name

    def emit_body(parent_el: ET.Element, link_name: str, joint_el: Optional[ET.Element]) -> None:
        link_el = links[link_name]
        bname = ascii_body_name(link_name)

        if joint_el is None:
            pos_str = "0 0 0.30"
            quat_str = "1 0 0 0"
        else:
            orig = joint_el.find("origin")
            xyz = [float(x) for x in orig.attrib.get("xyz", "0 0 0").split()] if orig is not None else [0.0, 0.0, 0.0]
            rpy = [float(x) for x in orig.attrib.get("rpy", "0 0 0").split()] if orig is not None else [0.0, 0.0, 0.0]
            qw, qx, qy, qz = _matrix_to_quat_wxyz(_rpy_to_matrix(*rpy))
            pos_str = f"{xyz[0]:.7f} {xyz[1]:.7f} {xyz[2]:.7f}"
            quat_str = f"{qw:.7f} {qx:.7f} {qy:.7f} {qz:.7f}"

        body_el = ET.SubElement(parent_el, "body", {"name": bname, "pos": pos_str, "quat": quat_str})

        if joint_el is None:
            ET.SubElement(body_el, "freejoint", {"name": "root"})
            ET.SubElement(body_el, "site", {"name": "imu_site", "pos": "0 0 0", "size": "0.015", "rgba": "1 0.8 0.1 0.8"})
            ET.SubElement(body_el, "camera", {"name": "track", "mode": "trackcom", "pos": "0.85 -0.95 0.55", "xyaxes": "0.75 0.66 0 -0.25 0.28 0.92"})
            # Belly collision box so chassis never sinks through ground if it ever drops.
            ET.SubElement(
                body_el,
                "geom",
                {
                    "name": "base_collision",
                    "type": "box",
                    "pos": "0 0 0",
                    "size": "0.21 0.095 0.045",
                    "rgba": "0.2 0.2 0.2 0.0",
                    "contype": "1",
                    "conaffinity": "1",
                    "group": "3",
                },
            )
        else:
            jname_urdf = joint_el.attrib["name"]
            if jname_urdf in URDF_JOINT_MAP:
                j_ascii, _leg, slot = URDF_JOINT_MAP[jname_urdf]
                axis_txt = joint_el.find("axis").attrib.get("xyz", "0 0 1")
                lo_deg, hi_deg = MOTOR_POSITION_LIMITS_DEG[slot]
                lo_rad, hi_rad = math.radians(lo_deg), math.radians(hi_deg)
                ET.SubElement(
                    body_el,
                    "joint",
                    {
                        "name": j_ascii,
                        "type": "hinge",
                        "axis": axis_txt,
                        "limited": "true",
                        "range": f"{lo_rad:.6f} {hi_rad:.6f}",
                        "armature": "0.012",
                        "damping": "0.15",
                        "frictionloss": "0.04",
                    },
                )
                tau_lim = JOINT_TORQUE_LIMIT_NM[slot]
                ET.SubElement(
                    actuators,
                    "motor",
                    {
                        "name": f"act_{j_ascii}",
                        "joint": j_ascii,
                        "ctrllimited": "true",
                        "ctrlrange": f"{-tau_lim:.2f} {tau_lim:.2f}",
                    },
                )

        # Inertial properties (exact copy from URDF).
        ine = link_el.find("inertial")
        if ine is not None:
            mass = float(ine.find("mass").attrib["value"])
            iori = ine.find("origin")
            ixyz = [float(x) for x in iori.attrib.get("xyz", "0 0 0").split()] if iori is not None else [0.0, 0.0, 0.0]
            irpy = [float(x) for x in iori.attrib.get("rpy", "0 0 0").split()] if iori is not None else [0.0, 0.0, 0.0]
            it = ine.find("inertia").attrib
            imat = np.array(
                [
                    [float(it["ixx"]), float(it["ixy"]), float(it["ixz"])],
                    [float(it["ixy"]), float(it["iyy"]), float(it["iyz"])],
                    [float(it["ixz"]), float(it["iyz"]), float(it["izz"])],
                ],
                dtype=np.float64,
            )
            rmat = _rpy_to_matrix(*irpy)
            imat = rmat @ imat @ rmat.T
            # MuJoCo fullinertia order: ixx iyy izz ixy ixz iyz
            ET.SubElement(
                body_el,
                "inertial",
                {
                    "pos": f"{ixyz[0]:.7f} {ixyz[1]:.7f} {ixyz[2]:.7f}",
                    "mass": f"{mass:.7f}",
                    "fullinertia": (
                        f"{imat[0,0]:.9e} {imat[1,1]:.9e} {imat[2,2]:.9e} "
                        f"{imat[0,1]:.9e} {imat[0,2]:.9e} {imat[1,2]:.9e}"
                    ),
                },
            )

        # Visual meshes (pure visual, zero collision overhead).
        for idx, vis in enumerate(link_el.findall("visual")):
            mesh_el = vis.find("geometry/mesh")
            if mesh_el is None:
                continue
            mesh_name, rgba = register_visual_mesh(mesh_el.attrib["filename"])
            vori = vis.find("origin")
            vxyz = [float(x) for x in vori.attrib.get("xyz", "0 0 0").split()] if vori is not None else [0.0, 0.0, 0.0]
            vrpy = [float(x) for x in vori.attrib.get("rpy", "0 0 0").split()] if vori is not None else [0.0, 0.0, 0.0]
            qw, qx, qy, qz = _matrix_to_quat_wxyz(_rpy_to_matrix(*vrpy))
            ET.SubElement(
                body_el,
                "geom",
                {
                    "name": f"{bname}_vis_{idx}",
                    "type": "mesh",
                    "mesh": mesh_name,
                    "pos": f"{vxyz[0]:.7f} {vxyz[1]:.7f} {vxyz[2]:.7f}",
                    "quat": f"{qw:.7f} {qx:.7f} {qy:.7f} {qz:.7f}",
                    "rgba": f"{rgba[0]:.3f} {rgba[1]:.3f} {rgba[2]:.3f} {rgba[3]:.3f}",
                    "contype": "0",
                    "conaffinity": "0",
                    "group": "1",
                },
            )

        # Keep the kinematic site at the nominal center even for a CAD contact mesh.
        if link_name in FOOT_LINK_TO_LEG:
            leg = FOOT_LINK_TO_LEG[link_name]
            spec = LEG_SPECS[leg]
            # Nominal foot center in base_link at URDF q=0:
            p_foot_base = np.array(
                [
                    spec.hip2_x_m + geom.calf_dx0_m,
                    spec.hip1_y_m + spec.side_sign * abs(geom.hip_lateral_offset_m),
                    -geom.thigh_length_m + geom.calf_dz0_m,
                ],
                dtype=np.float64,
            )
            t_foot_inv = np.linalg.inv(t_in_base[link_name])
            p_foot_local = (t_foot_inv[:3, :3] @ p_foot_base) + t_foot_inv[:3, 3]
            fpos = f"{p_foot_local[0]:.7f} {p_foot_local[1]:.7f} {p_foot_local[2]:.7f}"
            contact = {
                "name": f"foot_col_{leg.lower()}",
                "friction": "1.0 0.005 0.0001",
                "solref": "0.015 1.0",
                "contype": "1",
                "conaffinity": "1",
                "group": "1",
            }
            if foot_model == "sphere":
                contact.update(type="sphere", pos=fpos, size=f"{geom.foot_radius_m:.6f}",
                               rgba="0.15 0.15 0.15 0.9")
            elif foot_model == "mesh":
                collision = link_el.find("collision/geometry/mesh")
                if collision is None:
                    # The supplied left-front link has only a visual mesh.
                    visual = body_el.find(f"geom[@name='{bname}_vis_0']")
                    if visual is None:
                        raise ValueError(f"{link_name} 缺少足垫网格")
                    contact.update({k: visual.attrib[k] for k in ("mesh", "pos", "quat")})
                else:
                    path = (src_dir / collision.attrib["filename"]).resolve()
                    scale = collision.attrib.get("scale", "1 1 1")
                    mesh_name = f"pad_{leg.lower()}"
                    mesh_assets[mesh_name] = (str(path), scale)
                    origin = link_el.find("collision/origin")
                    if origin is not None:
                        contact["pos"] = origin.attrib.get("xyz", "0 0 0")
                        rpy = map(float, origin.attrib.get("rpy", "0 0 0").split())
                        quat = _matrix_to_quat_wxyz(_rpy_to_matrix(*rpy))
                        contact["quat"] = " ".join(map(str, quat))
                    contact["mesh"] = mesh_name
                contact.update(type="mesh", rgba="0 0 0 0")
            else:
                raise ValueError(f"未知足垫模型 {foot_model}")
            ET.SubElement(body_el, "geom", contact)
            ET.SubElement(
                body_el,
                "site",
                {
                    "name": f"foot_site_{leg.lower()}",
                    "pos": fpos,
                    "size": "0.008",
                    "rgba": "0.95 0.45 0.1 0.6",
                },
            )

        for child_j, child_link in children_of[link_name]:
            emit_body(body_el, child_link, child_j)

    emit_body(worldbody, "base_link", None)

    # Register all collected mesh assets.
    for mname, (mfile, mscale) in sorted(mesh_assets.items()):
        ET.SubElement(asset, "mesh", {"name": mname, "file": mfile, "scale": mscale})

    # IMU & velocity sensors on base_link.
    ET.SubElement(sensors, "framequat", {"name": "imu_quat", "objtype": "site", "objname": "imu_site"})
    ET.SubElement(sensors, "gyro", {"name": "imu_gyro", "site": "imu_site"})
    ET.SubElement(sensors, "accelerometer", {"name": "imu_acc", "site": "imu_site"})
    ET.SubElement(sensors, "framelinvel", {"name": "base_linvel", "objtype": "site", "objname": "imu_site"})

    xml_path = cache_dir / f"dogh7_{foot_model}.xml"
    ET.indent(mj, space="  ")
    ET.ElementTree(mj).write(xml_path, encoding="utf-8", xml_declaration=True)
    return xml_path


def directional_friction(vx: float, vy: float, weak: float, ratio: float) -> float:
    """Body-frame pad slip. Backward/right slip corresponds to forward/left push."""
    # Blend by squared direction cosines. Smooth the sign over 10 mm/s to
    # avoid switching the coefficient on every step near static contact.
    speed_sq = vx * vx + vy * vy
    if speed_sq < 1e-16:
        return weak * (1.0 + ratio) / 2.0
    direction = (vx * vx * math.tanh(vx / 0.01) + vy * vy * math.tanh(vy / 0.01)) / speed_sq
    return weak * (1.0 + 0.5 * (ratio - 1.0) * (1.0 + direction))


class DogH7MuJoCoSim:
    """Physics simulation wrapper driving DogH7 with MIT PD + OmniGaitController."""

    def __init__(
        self,
        urdf_path: str = DEFAULT_URDF_PATH,
        config: Optional[OmniGaitConfig] = None,
        mit_kp: Tuple[float, float, float] = DEFAULT_MIT_KP,
        mit_kd: Tuple[float, float, float] = DEFAULT_MIT_KD,
        ctrl_hz: float = 100.0,
        imu_delay_ms: float = 6.0,
        friction: float = 1.0,
        foot_model: str = "mesh",
        grip_ratio: float = 3.0,
    ) -> None:
        self.geom = RightRearLegGeometry()
        if not math.isfinite(grip_ratio) or grip_ratio < 1.0:
            raise ValueError("强弱摩擦比必须为有限数且至少为 1")
        self.grip_ratio = grip_ratio
        self.foot_model = foot_model
        self.xml_path = build_mjcf_from_urdf(urdf_path=urdf_path, geom=self.geom, foot_model=foot_model)
        self.model = mujoco.MjModel.from_xml_path(str(self.xml_path))
        self.base_id = self.model.body("base_link").id
        self.floor_id = self.model.geom("floor").id
        self.foot_ids = {self.model.geom(f"foot_col_{leg.lower()}").id for leg in LEG_ORDER}
        self.set_friction(friction)
        self.data = mujoco.MjData(self.model)
        self._contact_jac = np.zeros((3, self.model.nv))
        self.controller = OmniGaitController(config=config or OmniGaitConfig.usb_defaults(), geom=self.geom)
        self.mit_kp = mit_kp
        self.mit_kd = mit_kd
        dt = float(self.model.opt.timestep)
        self.ctrl_hz = float(ctrl_hz)
        self.imu_delay_ms = float(imu_delay_ms)
        self._ctrl_div = max(1, int(round((1.0 / max(1.0, self.ctrl_hz)) / dt)))
        self._imu_delay_steps = max(0, int(round((max(0.0, self.imu_delay_ms) / 1000.0) / dt)))
        self._step_counter = 0
        self._imu_hist: List[ImuState] = []
        self._last_out = None
        self.fault_mode: str = "normal"  # "normal" | "hard_cut" | "soft_damp" | "latched_zero"
        self._fault_elapsed_s: float = 0.0
        self._fault_kp_fade_s: float = 0.25
        self._fault_damp_max_s: float = 2.0
        self._fault_still_s: float = 0.0
        self._fault_hold_q: Dict[str, Tuple[float, float, float]] = {}
        self.damp_kd: Tuple[float, float, float] = DEFAULT_DAMP_KD

        # Precompute MuJoCo indices for the 12 joints and actuators.
        self.joint_info: Dict[str, Tuple[int, int, int, int]] = {}  # joint_name -> (qpos_adr, dof_adr, act_id, slot)
        self.leg_joints: Dict[str, Tuple[str, str, str]] = {
            "FL": ("fl_knee", "fl_hip_pitch", "fl_hip_roll"),
            "FR": ("fr_knee", "fr_hip_pitch", "fr_hip_roll"),
            "RL": ("rl_knee", "rl_hip_pitch", "rl_hip_roll"),
            "RR": ("rr_knee", "rr_hip_pitch", "rr_hip_roll"),
        }
        for leg in LEG_ORDER:
            for slot, jname in enumerate(self.leg_joints[leg]):
                jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, jname)
                aid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"act_{jname}")
                self.joint_info[jname] = (
                    int(self.model.jnt_qposadr[jid]),
                    int(self.model.jnt_dofadr[jid]),
                    int(aid),
                    slot,
                )

        self.imu_quat_adr = self._sensor_adr("imu_quat")
        self.imu_gyro_adr = self._sensor_adr("imu_gyro")
        self.base_linvel_adr = self._sensor_adr("base_linvel")
        self.foot_site_ids = {
            leg: mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, f"foot_site_{leg.lower()}")
            for leg in LEG_ORDER
        }
        self.reset()

    def set_friction(self, friction: float) -> None:
        if not math.isfinite(friction) or friction <= 0:
            raise ValueError("摩擦系数必须为有限正数")
        self.friction = friction
        # MuJoCo takes the maximum for equal-priority geoms.
        for geom_id in self.foot_ids | {self.floor_id}:
            self.model.geom_friction[geom_id, 0] = friction

    def _step_physics(self) -> None:
        if self.grip_ratio == 1.0:
            mujoco.mj_step(self.model, self.data)
            return
        model, data = self.model, self.data
        mujoco.mj_step1(model, data)
        # Resolve the ground velocity in the horizontal heading frame, even
        # while the body rolls and pitches. The floor is fixed.
        forward = data.xmat[self.base_id].reshape(3, 3)[:2, 0]
        length = np.linalg.norm(forward)
        if length < 1e-8:
            forward = np.array([1.0, 0.0])
        else:
            forward = forward / length
        changed = False
        for contact in data.contact:
            if contact.geom1 != self.floor_id or contact.geom2 not in self.foot_ids:
                continue
            body = model.geom_bodyid[contact.geom2]
            mujoco.mj_jac(model, data, self._contact_jac, None, contact.pos, body)
            vx, vy = (self._contact_jac @ data.qvel)[:2]
            longitudinal = forward[0] * vx + forward[1] * vy
            lateral = forward[0] * vy - forward[1] * vx
            mu = directional_friction(longitudinal, lateral, self.friction, self.grip_ratio)
            contact.friction[:2] = mu
            changed = True
        if changed:
            # step1 already built the friction pyramid. Refresh its Jacobian and
            # velocity terms so the new coefficients affect this very step.
            mujoco.mj_makeConstraint(model, data)
            mujoco.mj_projectConstraint(model, data)
            mujoco.mj_referenceConstraint(model, data)
        mujoco.mj_step2(model, data)

    def _sensor_adr(self, name: str) -> int:
        sid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, name)
        return int(self.model.sensor_adr[sid])

    def reset(self) -> None:
        mujoco.mj_resetData(self.model, self.data)
        nom = self.controller.nominal_stance_angles_deg()
        for leg in LEG_ORDER:
            for slot, jname in enumerate(self.leg_joints[leg]):
                qadr, _, _, _ = self.joint_info[jname]
                self.data.qpos[qadr] = math.radians(nom[leg][slot])
        # Start with feet just ~3 mm above ground for a gentle touch-down.
        self.data.qpos[0] = 0.0
        self.data.qpos[1] = 0.0
        self.data.qpos[2] = self.controller.cfg.stand_height_m + self.geom.foot_radius_m + 0.003
        self.data.qpos[3:7] = np.array([1.0, 0.0, 0.0, 0.0])
        self.data.qvel[:] = 0.0
        mujoco.mj_forward(self.model, self.data)
        self.controller.reset(initial_yaw_rad=0.0)
        self._step_counter = 0
        imu0 = self.read_imu()
        self._imu_hist = [imu0] * (self._imu_delay_steps + 1)
        dt_ctrl = float(self.model.opt.timestep) * self._ctrl_div
        self._last_out = self.controller.step(dt_ctrl, OmniVelocityCmd(0.0, 0.0, 0.0), imu0)
        self.fault_mode = "normal"
        self._fault_elapsed_s = 0.0
        self._fault_still_s = 0.0
        self._fault_hold_q.clear()

    def trigger_hard_cut(self) -> None:
        """Simulate current STM32 over-torque cut-off: instant Kp=0, Kd=0 on all 12 motors."""
        self.fault_mode = "hard_cut"
        self._fault_elapsed_s = 0.0

    def trigger_soft_damp(self, kp_fade_s: float = 0.25, damp_max_s: float = 2.0) -> None:
        """Simulate recommended over-torque protection: lock q_ref=q_now, fade Kp->0, pure damping descent."""
        self.fault_mode = "soft_damp"
        self._fault_elapsed_s = 0.0
        self._fault_kp_fade_s = max(0.0, kp_fade_s)
        self._fault_damp_max_s = max(0.2, damp_max_s)
        self._fault_still_s = 0.0
        self._fault_hold_q = {}
        for leg in LEG_ORDER:
            qs = []
            for jname in self.leg_joints[leg]:
                qadr, _, _, _ = self.joint_info[jname]
                qs.append(float(self.data.qpos[qadr]))
            self._fault_hold_q[leg] = (qs[0], qs[1], qs[2])

    def read_imu(self) -> ImuState:
        quat = self.data.sensordata[self.imu_quat_adr : self.imu_quat_adr + 4]
        gyro = self.data.sensordata[self.imu_gyro_adr : self.imu_gyro_adr + 3]
        linvel_world = self.data.sensordata[self.base_linvel_adr : self.base_linvel_adr + 3]
        roll, pitch, yaw = _quat_wxyz_to_euler_xyz(quat)

        # Project world linear velocity into horizontal body heading frame.
        cy, sy = math.cos(yaw), math.sin(yaw)
        vx_body = cy * float(linvel_world[0]) + sy * float(linvel_world[1])
        vy_body = -sy * float(linvel_world[0]) + cy * float(linvel_world[1])

        return ImuState(
            roll_rad=roll,
            pitch_rad=pitch,
            yaw_rad=yaw,
            gyro_x_rad_s=float(gyro[0]),
            gyro_y_rad_s=float(gyro[1]),
            gyro_z_rad_s=float(gyro[2]),
            vx_body_m_s=vx_body,
            vy_body_m_s=vy_body,
        )

    def step_control(
        self,
        cmd: OmniVelocityCmd,
        always_trot: bool = False,
    ) -> Tuple[ImuState, Dict[str, float]]:
        """Execute one physics step (2 ms) with hardware-faithful ctrl_hz + IMU delay + MIT PD."""
        dt = float(self.model.opt.timestep)
        imu_now = self.read_imu()
        self._imu_hist.append(imu_now)
        if len(self._imu_hist) > self._imu_delay_steps + 4:
            del self._imu_hist[0]
        imu_delayed = self._imu_hist[-(self._imu_delay_steps + 1)]

        if self._step_counter % self._ctrl_div == 0 or self._last_out is None:
            self._last_out = self.controller.step(
                dt * self._ctrl_div, cmd, imu_delayed, always_trot=always_trot
            )
        self._step_counter += 1
        out = self._last_out

        max_knee_motor_nm = 0.0
        max_other_motor_nm = 0.0
        max_knee_motor_vel = 0.0
        max_other_motor_vel = 0.0
        max_joint_vel = 0.0

        if self.fault_mode in ("hard_cut", "latched_zero"):
            self._fault_elapsed_s += dt
            for leg in LEG_ORDER:
                for slot, jname in enumerate(self.leg_joints[leg]):
                    _, dadr, aid, _ = self.joint_info[jname]
                    self.data.ctrl[aid] = 0.0
                    dq_now = float(self.data.qvel[dadr])
                    gear = JOINT_GEAR_RATIOS[slot]
                    motor_vel = abs(dq_now) * gear
                    if slot == 0:
                        max_knee_motor_vel = max(max_knee_motor_vel, motor_vel)
                    else:
                        max_other_motor_vel = max(max_other_motor_vel, motor_vel)
        elif self.fault_mode == "soft_damp":
            self._fault_elapsed_s += dt
            if self._fault_kp_fade_s > 1e-6:
                kp_scale = max(0.0, 1.0 - self._fault_elapsed_s / self._fault_kp_fade_s)
            else:
                kp_scale = 0.0
            kd_blend = 1.0 - kp_scale
            for leg in LEG_ORDER:
                for slot, jname in enumerate(self.leg_joints[leg]):
                    qadr, dadr, aid, _ = self.joint_info[jname]
                    q_hold = self._fault_hold_q[leg][slot]
                    q_now = float(self.data.qpos[qadr])
                    dq_now = float(self.data.qvel[dadr])
                    kp_eff = self.mit_kp[slot] * kp_scale
                    kd_eff = self.mit_kd[slot] * kp_scale + self.damp_kd[slot] * kd_blend
                    tau = kp_eff * (q_hold - q_now) - kd_eff * dq_now
                    tau_lim = JOINT_TORQUE_LIMIT_NM[slot]
                    tau = max(-tau_lim, min(tau_lim, tau))
                    self.data.ctrl[aid] = tau

                    gear = JOINT_GEAR_RATIOS[slot]
                    motor_nm = abs(tau) / gear
                    motor_vel = abs(dq_now) * gear
                    max_joint_vel = max(max_joint_vel, abs(dq_now))
                    if slot == 0:
                        max_knee_motor_nm = max(max_knee_motor_nm, motor_nm)
                        max_knee_motor_vel = max(max_knee_motor_vel, motor_vel)
                    else:
                        max_other_motor_nm = max(max_other_motor_nm, motor_nm)
                        max_other_motor_vel = max(max_other_motor_vel, motor_vel)
            # Once landed and still for 0.30 s (or timeout), relax completely to zero-output latch.
            if self._fault_elapsed_s > self._fault_kp_fade_s + 0.25:
                if max_joint_vel < 0.08:
                    self._fault_still_s += dt
                else:
                    self._fault_still_s = 0.0
                if self._fault_still_s >= 0.30 or self._fault_elapsed_s >= self._fault_damp_max_s:
                    self.fault_mode = "latched_zero"
        else:
            for leg in LEG_ORDER:
                for slot, jname in enumerate(self.leg_joints[leg]):
                    qadr, dadr, aid, _ = self.joint_info[jname]
                    q_ref = math.radians(out.joint_deg[leg][slot])
                    q_now = float(self.data.qpos[qadr])
                    dq_now = float(self.data.qvel[dadr])

                    # Exact 1:1 match to DogH7 firmware MIT pure PD (dq_ref = 0):
                    # tau = Kp * (q_ref - q_now) - Kd * dq_now
                    tau = self.mit_kp[slot] * (q_ref - q_now) - self.mit_kd[slot] * dq_now
                    tau_lim = JOINT_TORQUE_LIMIT_NM[slot]
                    tau = max(-tau_lim, min(tau_lim, tau))
                    self.data.ctrl[aid] = tau

                    gear = JOINT_GEAR_RATIOS[slot]
                    motor_nm = abs(tau) / gear
                    motor_vel = abs(dq_now) * gear
                    if slot == 0:
                        max_knee_motor_nm = max(max_knee_motor_nm, motor_nm)
                        max_knee_motor_vel = max(max_knee_motor_vel, motor_vel)
                    else:
                        max_other_motor_nm = max(max_other_motor_nm, motor_nm)
                        max_other_motor_vel = max(max_other_motor_vel, motor_vel)

        self._step_physics()
        stats = {
            "base_x": float(self.data.qpos[0]),
            "base_y": float(self.data.qpos[1]),
            "base_z": float(self.data.qpos[2]),
            "base_vz": float(self.data.qvel[2]),
            "max_knee_motor_nm": max_knee_motor_nm,
            "max_other_motor_nm": max_other_motor_nm,
            "max_knee_motor_vel": max_knee_motor_vel,
            "max_other_motor_vel": max_other_motor_vel,
            "is_trotting": 1.0 if (self.fault_mode == "normal" and out.is_trotting) else 0.0,
        }
        return imu_now, stats


# Scripted omnidirectional demo timeline (real-hardware-safe velocities): (duration_s, label, OmniVelocityCmd)
DEMO_TIMELINE: Tuple[Tuple[float, str, OmniVelocityCmd], ...] = (
    (1.2, "站立稳定", OmniVelocityCmd(0.0, 0.0, 0.0)),
    (3.5, f"前进 +X (vx=+{WALK_X_M_S})", OmniVelocityCmd(WALK_X_M_S, 0.0, 0.0)),
    (3.5, f"左横移 +Y (vy=+{WALK_Y_M_S})", OmniVelocityCmd(0.0, WALK_Y_M_S, 0.0)),
    (3.5, f"右横移 -Y (vy=-{WALK_Y_M_S})", OmniVelocityCmd(0.0, -WALK_Y_M_S, 0.0)),
    (3.5, f"原地左转 +Yaw (wz=+{TURN_RAD_S})", OmniVelocityCmd(0.0, 0.0, TURN_RAD_S)),
    (3.5, "斜向行进 + 转弯 (vx=+0.13, vy=+0.08, wz=-0.25)", OmniVelocityCmd(0.13, 0.08, -0.25)),
    (3.0, f"后退 -X (vx={BACKWARD_M_S})", OmniVelocityCmd(BACKWARD_M_S, 0.0, 0.0)),
    (2.0, "减速停稳", OmniVelocityCmd(0.0, 0.0, 0.0)),
)


def sample_demo_command(sim_time_s: float, loop: bool = True) -> Tuple[str, OmniVelocityCmd]:
    total = sum(seg[0] for seg in DEMO_TIMELINE)
    t = sim_time_s % total if loop else min(sim_time_s, total - 1e-6)
    acc = 0.0
    for dur, label, cmd in DEMO_TIMELINE:
        acc += dur
        if t < acc:
            return label, cmd
    return DEMO_TIMELINE[-1][1], DEMO_TIMELINE[-1][2]


def run_headless(sim: DogH7MuJoCoSim, args: argparse.Namespace) -> int:
    total_dur = args.duration
    if total_dur is None:
        total_dur = sum(seg[0] for seg in DEMO_TIMELINE) if args.demo else 6.0

    dt = float(sim.model.opt.timestep)
    steps = int(round(total_dur / dt))
    fixed_cmd = OmniVelocityCmd(args.vx, args.vy, args.wz)

    max_roll_deg = 0.0
    max_pitch_deg = 0.0
    min_z = 99.0
    peak_knee_nm = 0.0
    peak_other_nm = 0.0
    peak_knee_vel = 0.0
    peak_other_vel = 0.0
    last_label = ""
    seg_samples: Dict[str, List[Tuple[float, float, float]]] = {}

    print(f"[MuJoCo Headless] 模型: {sim.xml_path} | 足垫={sim.foot_model} | μ={sim.friction:g}～{sim.friction * sim.grip_ratio:g} | 低摩擦轨迹={sim.controller.cfg.low_friction}")
    print(
        f"[MuJoCo Headless] 实机对标: 控制={sim.ctrl_hz:.0f} Hz | IMU延迟={sim.imu_delay_ms:.0f} ms | "
        f"T={sim.controller.cfg.trot_period_s:.2f} s | 抬脚={sim.controller.cfg.step_height_m*1000:.0f} mm | "
        f"站高={sim.controller.cfg.stand_height_m*1000:.0f} mm | IMU闭环={'ON' if sim.controller.cfg.imu_enabled else 'OFF'}"
    )

    for step_idx in range(steps):
        sim_t = step_idx * dt
        if args.demo:
            label, cmd = sample_demo_command(sim_t, loop=False)
        else:
            label, cmd = f"固定指令 vx={fixed_cmd.vx_m_s:+.2f} vy={fixed_cmd.vy_m_s:+.2f} wz={fixed_cmd.wz_rad_s:+.2f}", fixed_cmd

        if label != last_label:
            print(f"  t={sim_t:5.2f}s -> {label}")
            last_label = label

        imu, st = sim.step_control(cmd, always_trot=args.always_trot)

        roll_deg = abs(math.degrees(imu.roll_rad))
        pitch_deg = abs(math.degrees(imu.pitch_rad))
        max_roll_deg = max(max_roll_deg, roll_deg)
        max_pitch_deg = max(max_pitch_deg, pitch_deg)
        min_z = min(min_z, st["base_z"])
        peak_knee_nm = max(peak_knee_nm, st["max_knee_motor_nm"])
        peak_other_nm = max(peak_other_nm, st["max_other_motor_nm"])
        peak_knee_vel = max(peak_knee_vel, st["max_knee_motor_vel"])
        peak_other_vel = max(peak_other_vel, st["max_other_motor_vel"])

        seg_samples.setdefault(label, []).append((imu.vx_body_m_s, imu.vy_body_m_s, imu.gyro_z_rad_s))

        if step_idx % 500 == 0 and step_idx > 0:
            print(
                f"    [t={sim_t:5.2f}s] pos=({st['base_x']:+.2f},{st['base_y']:+.2f},{st['base_z']:.3f})m | "
                f"vel=({imu.vx_body_m_s:+.2f},{imu.vy_body_m_s:+.2f})m/s wz={imu.gyro_z_rad_s:+.2f}rad/s | "
                f"R/P=({math.degrees(imu.roll_rad):+.1f},{math.degrees(imu.pitch_rad):+.1f})° | "
                f"tau=({st['max_knee_motor_nm']:.2f}/{st['max_other_motor_nm']:.2f})Nm | "
                f"w_m=({st['max_knee_motor_vel']:.1f}/{st['max_other_motor_vel']:.1f})rad/s"
            )

    print("\n=== 仿真汇总 ===")
    for label, samples in seg_samples.items():
        # Average over second half of each segment (steady-state).
        steady = samples[len(samples) // 3 :] or samples
        avg_vx = sum(s[0] for s in steady) / len(steady)
        avg_vy = sum(s[1] for s in steady) / len(steady)
        avg_wz = sum(s[2] for s in steady) / len(steady)
        print(f"  {label:46s} => 实测均值 vx={avg_vx:+.3f} m/s, vy={avg_vy:+.3f} m/s, wz={avg_wz:+.3f} rad/s")

    knee_lim_nm = JOINT_TORQUE_LIMIT_NM[0] / JOINT_GEAR_RATIOS[0]
    other_lim_nm = min(JOINT_TORQUE_LIMIT_NM[1:])
    print(
        f"  姿态峰值: max|roll|={max_roll_deg:.2f}°, max|pitch|={max_pitch_deg:.2f}°, min_z={min_z:.3f} m\n"
        f"  电机侧峰值扭矩: 膝(A/D/a/d)={peak_knee_nm:.2f} / {knee_lim_nm:.2f} Nm | 大腿&髋(其余)={peak_other_nm:.2f} / {other_lim_nm:.2f} Nm\n"
        f"  电机侧峰值转速: 膝(A/D/a/d)={peak_knee_vel:.2f} / 9.00 rad/s | 大腿&髋(其余)={peak_other_vel:.2f} / 3.00 rad/s"
    )
    survived = (
        (min_z > 0.18)
        and (max_roll_deg < 10.0)
        and (max_pitch_deg < 10.0)
        and (peak_knee_nm < knee_lim_nm * 0.85)
        and (peak_other_nm < other_lim_nm * 0.80)
        and (peak_knee_vel <= 9.0)
        and (peak_other_vel <= 3.0)
    )
    print(f"  仿真指标检查: {'PASS (通过当前仿真阈值)' if survived else 'WARN (有指标接近实机限值)'}")
    return 0 if survived else 1


class _X11HoldKeyboard:
    """Poll true real-time held keys via X11 XQueryKeymap when the MuJoCo window is focused.

    Provides zero-latency press/release and simultaneous multi-key combinations
    (e.g. Up + Left + Z for diagonal walk + yaw), with automatic fallback when
    not running under X11.
    """

    KEYSYMS: Tuple[str, ...] = (
        "Up", "Down", "Left", "Right",
        "z", "x", "comma", "period",
        "Shift_L", "Shift_R",
    )

    def __init__(self) -> None:
        self._x11 = None
        self._dpy = None
        self._keycodes: Dict[str, int] = {}
        self._buf = (ctypes.c_char * 32)()
        lib_name = ctypes.util.find_library("X11")
        if not lib_name or not os.environ.get("DISPLAY"):
            return
        try:
            x11 = ctypes.cdll.LoadLibrary(lib_name)
            x11.XOpenDisplay.restype = ctypes.c_void_p
            x11.XOpenDisplay.argtypes = [ctypes.c_char_p]
            x11.XCloseDisplay.argtypes = [ctypes.c_void_p]
            x11.XStringToKeysym.argtypes = [ctypes.c_char_p]
            x11.XStringToKeysym.restype = ctypes.c_ulong
            x11.XKeysymToKeycode.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
            x11.XKeysymToKeycode.restype = ctypes.c_ubyte
            x11.XQueryKeymap.argtypes = [ctypes.c_void_p, ctypes.c_char * 32]
            x11.XGetInputFocus.argtypes = [
                ctypes.c_void_p,
                ctypes.POINTER(ctypes.c_ulong),
                ctypes.POINTER(ctypes.c_int),
            ]
            x11.XFetchName.argtypes = [
                ctypes.c_void_p,
                ctypes.c_ulong,
                ctypes.POINTER(ctypes.c_char_p),
            ]
            x11.XQueryTree.argtypes = [
                ctypes.c_void_p,
                ctypes.c_ulong,
                ctypes.POINTER(ctypes.c_ulong),
                ctypes.POINTER(ctypes.c_ulong),
                ctypes.POINTER(ctypes.c_void_p),
                ctypes.POINTER(ctypes.c_uint),
            ]
            x11.XFree.argtypes = [ctypes.c_void_p]

            dpy = x11.XOpenDisplay(None)
            if not dpy:
                return
            self._x11 = x11
            self._dpy = ctypes.c_void_p(dpy)
            for name in self.KEYSYMS:
                ks = x11.XStringToKeysym(name.encode("ascii"))
                if ks:
                    kc = int(x11.XKeysymToKeycode(self._dpy, ks))
                    if 0 < kc < 256:
                        self._keycodes[name] = kc
        except Exception:
            self.close()

    @property
    def available(self) -> bool:
        return self._dpy is not None and bool(self._keycodes)

    def _window_has_mujoco_title(self, win_id: int) -> bool:
        if not self._x11 or not self._dpy or win_id <= 1:
            return False
        cur = win_id
        for _ in range(8):
            title = ctypes.c_char_p()
            if self._x11.XFetchName(self._dpy, cur, ctypes.byref(title)) and title.value:
                name_bytes = title.value
                self._x11.XFree(title)
                if b"MuJoCo" in name_bytes or b"mujoco" in name_bytes:
                    return True
            root_w = ctypes.c_ulong(0)
            parent_w = ctypes.c_ulong(0)
            children_p = ctypes.c_void_p(0)
            nchildren = ctypes.c_uint(0)
            ok = self._x11.XQueryTree(
                self._dpy,
                cur,
                ctypes.byref(root_w),
                ctypes.byref(parent_w),
                ctypes.byref(children_p),
                ctypes.byref(nchildren),
            )
            if children_p.value:
                self._x11.XFree(children_p)
            if not ok or parent_w.value == 0 or parent_w.value == root_w.value or parent_w.value == cur:
                break
            cur = parent_w.value
        return False

    def held_keys(self) -> Set[str]:
        if not self.available:
            return set()
        win = ctypes.c_ulong(0)
        revert = ctypes.c_int(0)
        self._x11.XGetInputFocus(self._dpy, ctypes.byref(win), ctypes.byref(revert))
        if not self._window_has_mujoco_title(int(win.value)):
            return set()
        self._x11.XQueryKeymap(self._dpy, self._buf)
        raw = bytes(self._buf)
        held: Set[str] = set()
        for name, kc in self._keycodes.items():
            if raw[kc >> 3] & (1 << (kc & 7)):
                held.add(name)
        return held

    def close(self) -> None:
        if self._x11 is not None and self._dpy is not None:
            try:
                self._x11.XCloseDisplay(self._dpy)
            except Exception:
                pass
        self._x11 = None
        self._dpy = None


def run_drop_compare_headless(sim: DogH7MuJoCoSim) -> int:
    """Compare hard zero-torque cut-off vs soft-damping descent from standing and walking."""
    dt = float(sim.model.opt.timestep)
    base_col_id = mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_GEOM, "base_collision")
    floor_id = mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_GEOM, "floor")

    def run_case(scenario: str, walk_cmd: OmniVelocityCmd, warm_s: float, mode: str) -> Dict[str, float]:
        sim.reset()
        for _ in range(int(round(warm_s / dt))):
            sim.step_control(walk_cmd)

        z0 = float(sim.data.qpos[2])
        if mode == "hard_cut":
            sim.trigger_hard_cut()
        else:
            sim.trigger_soft_damp(kp_fade_s=0.25, damp_max_s=2.0)

        max_down_vz = 0.0
        touchdown_s = -1.0
        belly_impact_n = 0.0
        max_acc_g = 0.0
        peak_knee_nm = 0.0
        peak_other_nm = 0.0
        prev_vz = float(sim.data.qvel[2])

        for idx in range(int(round(2.5 / dt))):
            t_f = (idx + 1) * dt
            _, st = sim.step_control(OmniVelocityCmd(0.0, 0.0, 0.0))
            vz = st["base_vz"]
            acc_g = abs((vz - prev_vz) / dt) / 9.81
            prev_vz = vz
            max_down_vz = max(max_down_vz, -vz)
            max_acc_g = max(max_acc_g, acc_g)
            peak_knee_nm = max(peak_knee_nm, st["max_knee_motor_nm"])
            peak_other_nm = max(peak_other_nm, st["max_other_motor_nm"])

            # Check chassis belly <-> floor contact force.
            for ci in range(sim.data.ncon):
                c = sim.data.contact[ci]
                if {c.geom1, c.geom2} == {base_col_id, floor_id}:
                    if touchdown_s < 0.0:
                        touchdown_s = t_f
                    cf = np.zeros(6, dtype=np.float64)
                    mujoco.mj_contactForce(sim.model, sim.data, ci, cf)
                    belly_impact_n = max(belly_impact_n, float(cf[0]))

        return {
            "z0": z0,
            "z_end": float(sim.data.qpos[2]),
            "touchdown_s": touchdown_s,
            "max_down_vz": max_down_vz,
            "belly_impact_n": belly_impact_n,
            "max_acc_g": max_acc_g,
            "peak_knee_nm": peak_knee_nm,
            "peak_other_nm": peak_other_nm,
        }

    print("=" * 84)
    print("DogH7 超扭矩保护策略物理仿真对比：旧方案(直接断电 Kp=0,Kd=0) vs 新方案(退刚度+纯阻尼缓降)")
    print("=" * 84)
    for scenario, cmd, warm_s in [
        ("场景A：四足站立中触发保护", OmniVelocityCmd(0.0, 0.0, 0.0), 1.0),
        ("场景B：前进小跑中触发保护 (vx=+0.18)", OmniVelocityCmd(0.18, 0.0, 0.0), 2.0),
    ]:
        h = run_case(scenario, cmd, warm_s, "hard_cut")
        s = run_case(scenario, cmd, warm_s, "soft_damp")
        print(f"\n[{scenario}] (触发时站高 {h['z0']*1000:.0f} mm)")
        print(
            f"  旧方案 硬断电(Kp=0,Kd=0): 触地耗时={h['touchdown_s']:.2f}s | 最大砸地速度={h['max_down_vz']:.2f} m/s | "
            f"机身触地冲击力={h['belly_impact_n']:6.1f} N | 竖直冲击={h['max_acc_g']:5.1f} g"
        )
        print(
            f"  新方案 阻尼缓降(0.25s+Kd): 触地耗时={s['touchdown_s']:.2f}s | 最大下降速度={s['max_down_vz']:.2f} m/s | "
            f"机身触地冲击力={s['belly_impact_n']:6.1f} N | 竖直冲击={s['max_acc_g']:5.1f} g | "
            f"缓降峰值扭矩(膝/其余)=({s['peak_knee_nm']:.2f}/{s['peak_other_nm']:.2f})Nm"
        )
        if h["belly_impact_n"] > 1.0:
            drop_pct = (1.0 - s["belly_impact_n"] / h["belly_impact_n"]) * 100.0
            vel_pct = (1.0 - s["max_down_vz"] / max(1e-6, h["max_down_vz"])) * 100.0
            print(f"  => 对比效果: 砸地速度降低 {vel_pct:.0f}%，机身撞地冲击力降低 {drop_pct:.0f}%")
    return 0


def run_viewer(sim: DogH7MuJoCoSim, args: argparse.Namespace) -> int:
    lock = threading.Lock()
    has_cli_vel = (abs(args.vx) > 1e-6) or (abs(args.vy) > 1e-6) or (abs(args.wz) > 1e-6)
    state = {
        "cli_vx": float(args.vx),
        "cli_vy": float(args.vy),
        "cli_wz": float(args.wz),
        "use_cli_vel": has_cli_vel,
        "demo": bool(args.demo),
        "drop_compare": bool(args.drop_compare),
        "always_trot": bool(args.always_trot),
        "reset_req": False,
        "fault_req": "",
        # Fallback hold timestamps (used only if X11 XQueryKeymap is unavailable, e.g. Wayland).
        "fb_press": {},
    }

    # Base hold speeds (real-hardware-safe m/s and rad/s); holding Shift boosts by 1.25x.
    hold_vx = WALK_X_M_S
    hold_vy = WALK_Y_M_S
    hold_wz = TURN_RAD_S
    fb_hold_timeout_s = 0.55

    # GLFW keycodes for toggle keys + Wayland fallback:
    fb_code_to_name = {
        265: "Up",
        264: "Down",
        263: "Left",
        262: "Right",
        90: "z",
        88: "x",
        44: "comma",
        46: "period",
    }

    def on_key(keycode: int) -> None:
        now = time.monotonic()
        with lock:
            if keycode in fb_code_to_name:
                state["demo"] = False
                state["drop_compare"] = False
                state["use_cli_vel"] = False
                state["fb_press"][fb_code_to_name[keycode]] = now
            elif keycode == 49:  # '1' -> trigger old hard cut-off
                state["drop_compare"] = False
                state["fault_req"] = "hard_cut"
            elif keycode == 50:  # '2' -> trigger new soft-damping descent
                state["drop_compare"] = False
                state["fault_req"] = "soft_damp"
            elif keycode == 77:  # M -> toggle scripted omni demo
                state["drop_compare"] = False
                state["demo"] = not state["demo"]
                state["use_cli_vel"] = False
                print(f"[控制] 自动全向演示: {'开启' if state['demo'] else '关闭'}")
            elif keycode == 73:  # I -> toggle IMU stabilization
                sim.controller.cfg.imu_enabled = not sim.controller.cfg.imu_enabled
                print(f"[控制] IMU 姿态闭环: {'开启' if sim.controller.cfg.imu_enabled else '关闭'}")
            elif keycode == 82:  # R -> reset
                state["reset_req"] = True
                print("[控制] 重置机器狗到初始站立状态")

    x11_kb = _X11HoldKeyboard()
    mode_desc = "X11 实时按住检测（零松手延迟，支持多键组合）" if x11_kb.available else "按住连发检测模式"

    print("=" * 74)
    print(f"DogH7 MuJoCo 实机安全参数全向仿真 — 按住即走模式 [{mode_desc}]")
    print(
        f"  参数: 周期 T={sim.controller.cfg.trot_period_s:.2f}s | 抬脚 h={sim.controller.cfg.step_height_m*1000:.0f}mm | "
        f"站高 H={sim.controller.cfg.stand_height_m*1000:.0f}mm | 控制={sim.ctrl_hz:.0f}Hz | IMU延迟={sim.imu_delay_ms:.0f}ms"
    )
    print("  点一下 3D 窗口获取焦点后，按住走、松手立刻自动停稳：")
    print(f"    ↑ / ↓             : 按住前进 / 后退 (vx = +{hold_vx} / {BACKWARD_M_S} m/s)")
    print(f"    ← / →             : 按住左横移 / 右横移 (vy = ±{hold_vy} m/s)")
    print(f"    Z / X (或 , / .)  : 按住原地左转 / 右转 (wz = ±{hold_wz} rad/s)")
    print("    按住 Shift        : 小幅提速档 (1.25×，支持多键同时组合斜走+转弯)")
    print("    1                 : 模拟【旧方案】超扭矩瞬间断电（Kp=0, Kd=0 砸地）")
    print("    2                 : 模拟【新方案】超扭矩退刚度 + 纯阻尼缓降（温柔软趴）")
    print("    M                 : 切换自动全向演示（按方向键自动退出演示）")
    print("    I                 : 开关 IMU 姿态稳定闭环")
    print("    R                 : 重置机器狗（断电/缓降后按 R 重新站起来）")
    print("=" * 74)

    dt = float(sim.model.opt.timestep)
    render_div = max(1, int(round((1.0 / 60.0) / dt)))  # Sync 3D viewer at ~60 Hz so physics stays 1.00x real-time
    last_print = time.monotonic()
    last_print_sim_t = sim.data.time
    wall_t0 = time.monotonic()
    sim_t0 = sim.data.time
    demo_t0 = sim.data.time
    last_demo_label = ""
    last_held: Set[str] = set()
    # Auto drop-compare state machine: alternates Hard Cut (4.0s) vs Soft-Damp (4.5s)
    dc_round = 0
    dc_elapsed = 0.0
    dc_triggered = False
    viewer_step = 0

    try:
        with mujoco.viewer.launch_passive(sim.model, sim.data, key_callback=on_key) as viewer:
            cam_id = mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_CAMERA, "track")
            if cam_id >= 0:
                viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
                viewer.cam.fixedcamid = cam_id

            while viewer.is_running():
                step_start = time.monotonic()
                held: Set[str] = set()
                if x11_kb.available:
                    held = x11_kb.held_keys()
                else:
                    with lock:
                        held = {
                            k for k, ts in state["fb_press"].items()
                            if (step_start - ts) <= fb_hold_timeout_s
                        }

                move_keys_held = bool(held & {"Up", "Down", "Left", "Right", "z", "x", "comma", "period"})

                with lock:
                    if state["reset_req"]:
                        sim.reset()
                        wall_t0 = time.monotonic()
                        sim_t0 = sim.data.time
                        last_print_sim_t = sim.data.time
                        demo_t0 = sim.data.time
                        dc_elapsed = 0.0
                        dc_triggered = False
                        state["reset_req"] = False
                    fault_req = state["fault_req"]
                    state["fault_req"] = ""
                    if move_keys_held:
                        state["demo"] = False
                        state["drop_compare"] = False
                        state["use_cli_vel"] = False
                    is_demo = state["demo"]
                    is_drop_compare = state["drop_compare"]
                    use_cli = state["use_cli_vel"]
                    always_trot = state["always_trot"]
                    cli_cmd = OmniVelocityCmd(state["cli_vx"], state["cli_vy"], state["cli_wz"])

                if fault_req == "hard_cut":
                    sim.trigger_hard_cut()
                    print("[保护模拟] >>> 触发【旧方案】瞬间断电 (Kp=0, Kd=0)！按 R 重置站起")
                elif fault_req == "soft_damp":
                    sim.trigger_soft_damp(kp_fade_s=0.25, damp_max_s=2.0)
                    print("[保护模拟] >>> 触发【新方案】0.25s 退刚度 + 纯阻尼缓降！按 R 重置站起")

                if is_drop_compare:
                    if dc_elapsed == 0.0:
                        sim.reset()
                        wall_t0 = time.monotonic()
                        sim_t0 = sim.data.time
                        last_print_sim_t = sim.data.time
                        mode_name = "第 1 轮【旧方案：瞬间断电砸地】" if (dc_round % 2 == 0) else "第 2 轮【新方案：0.25s退刚度 + 纯阻尼缓降】"
                        print(f"\n[对比演示] {mode_name} — 先稳定站立 1.2s，随后触发超扭矩保护...")
                    cmd = OmniVelocityCmd(0.0, 0.0, 0.0)
                    if not dc_triggered and dc_elapsed >= 1.2:
                        dc_triggered = True
                        if dc_round % 2 == 0:
                            sim.trigger_hard_cut()
                            print("[对比演示] >>> 触发硬断电 (Kp=0, Kd=0)！")
                        else:
                            sim.trigger_soft_damp(kp_fade_s=0.25, damp_max_s=2.0)
                            print("[对比演示] >>> 触发柔顺退刚度 + 纯阻尼缓降！")
                    dc_elapsed += dt
                    round_dur = 3.8 if (dc_round % 2 == 0) else 4.5
                    if dc_elapsed >= round_dur:
                        dc_round += 1
                        dc_elapsed = 0.0
                        dc_triggered = False
                elif is_demo:
                    label, cmd = sample_demo_command(sim.data.time - demo_t0, loop=True)
                    if label != last_demo_label:
                        print(f"[自动演示] {label}")
                        last_demo_label = label
                elif use_cli:
                    cmd = cli_cmd
                else:
                    scale = 1.25 if ("Shift_L" in held or "Shift_R" in held) else 1.0
                    vx = 0.0
                    if ("Up" in held) != ("Down" in held):
                        vx = (hold_vx if "Up" in held else BACKWARD_M_S) * scale
                    vy = ((1.0 if "Left" in held else 0.0) - (1.0 if "Right" in held else 0.0)) * hold_vy * scale
                    wz_pos = 1.0 if ("z" in held or "comma" in held) else 0.0
                    wz_neg = 1.0 if ("x" in held or "period" in held) else 0.0
                    wz = (wz_pos - wz_neg) * hold_wz * scale
                    cmd = OmniVelocityCmd(vx, vy, wz)
                    if held != last_held:
                        last_held = set(held)
                        if move_keys_held:
                            print(f"[按键] vx={cmd.vx_m_s:+.2f} m/s | vy={cmd.vy_m_s:+.2f} m/s | wz={cmd.wz_rad_s:+.2f} rad/s")
                        else:
                            print("[按键] 松手停稳 -> vx=0.00 vy=0.00 wz=0.00")

                imu, st = sim.step_control(cmd, always_trot=always_trot)
                viewer_step += 1
                if viewer_step % render_div == 0:
                    viewer.sync()

                now = time.monotonic()
                if now - last_print >= 1.0:
                    wall_dt = max(1e-6, now - last_print)
                    rtf = (sim.data.time - last_print_sim_t) / wall_dt
                    last_print = now
                    last_print_sim_t = sim.data.time
                    print(
                        f"[t={sim.data.time:5.1f}s RTF={rtf:.2f}x] mode={sim.fault_mode:10s} | z={st['base_z']:.3f}m | "
                        f"IMU R/P=({math.degrees(imu.roll_rad):+.1f},{math.degrees(imu.pitch_rad):+.1f})° | "
                        f"tau(knee/other)=({st['max_knee_motor_nm']:.1f}/{st['max_other_motor_nm']:.1f})Nm"
                    )

                # Pace simulation accurately to 1.00x wall-clock time (resync if stalled >0.25s).
                sim_elapsed = sim.data.time - sim_t0
                wall_elapsed = time.monotonic() - wall_t0
                ahead_s = sim_elapsed - wall_elapsed
                if ahead_s > 0.0:
                    time.sleep(ahead_s)
                elif ahead_s < -0.25:
                    wall_t0 = time.monotonic()
                    sim_t0 = sim.data.time
    finally:
        x11_kb.close()

    return 0


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="DogH7 MuJoCo 全向运动物理仿真")
    p.add_argument("--foot-model", choices=["mesh", "sphere"], default="mesh", help="足垫接触形状，默认 CAD 网格")
    p.add_argument("--grip-ratio", type=float, default=None, help="强弱方向摩擦系数比，1 为各向同性")
    p.add_argument("--friction", type=float, default=None, help="弱方向滑动摩擦系数（方向摩擦默认 0.15）")
    p.add_argument("--compare-slip", action="store_true", help="对比两种步态在四个方向的接触点滑移，默认测试 1.0 / 0.25 / 0.15 / 0.08")
    leveling = p.add_mutually_exclusive_group()
    leveling.add_argument("--level-experiment", action="store_true", help="仅仿真启用后退和左移调平试验")
    leveling.add_argument("--compare-leveling", action="store_true", help="输出当前版与调平试验的四向对比 CSV")
    p.add_argument("--flat-stance", action="store_true", help="前后腿等高，保留平均高度（默认 245 mm），可与调平试验组合")
    p.add_argument("--urdf", default=DEFAULT_URDF_PATH, help="robot.urdf 路径")
    p.add_argument("--demo", action="store_true", help="运行自动全向运动演示序列（前进/横移/自转/斜行/后退）")
    p.add_argument("--drop-compare", action="store_true", help="循环对比演示：硬断电砸地 vs 柔顺阻尼缓降")
    p.add_argument("--headless", action="store_true", help="无窗口快速仿真并输出速度/姿态/扭矩统计报告")
    p.add_argument("--duration", type=float, default=None, help="headless 模式仿真时长（秒）")
    p.add_argument("--vx", type=float, default=0.0, help="初始前进速度 (m/s, +X 向前)")
    p.add_argument("--vy", type=float, default=0.0, help="初始横移速度 (m/s, +Y 向左)")
    p.add_argument("--wz", type=float, default=0.0, help="初始转向角速度 (rad/s, +Z 左转)")
    p.add_argument("--no-imu", action="store_true", help="关闭 IMU 姿态稳定闭环（用于对比测试）")
    p.add_argument("--always-trot", action="store_true", help="零速度时保持原地踏步")
    p.add_argument("--stand-height", type=float, default=OmniGaitConfig.stand_height_m, help="站立高度 (m，默认 %(default).3f)")
    p.add_argument("--walk-height", type=float, default=OmniGaitConfig.walk_height_m, help="行走标称高度 (m，默认 %(default).3f)")
    profiles = p.add_mutually_exclusive_group()
    profiles.add_argument("--slick-floor", action="store_true", help="低抓地力地面，前进和左移采用短抬脚及延长支撑")
    profiles.add_argument("--low-friction", action="store_true", help="启用低摩擦模式，优化前进和左移")
    profiles.add_argument("--support-low-friction", action="store_true", help="使用上一版支撑补偿模式")
    profiles.add_argument("--previous-low-friction", action="store_true", help="使用上一版方向优化模式")
    profiles.add_argument("--legacy-low-friction", action="store_true", help="使用初版低摩擦模式")
    p.add_argument("--step-height", type=float, default=None, help="抬脚高度 m（常规 0.028，低摩擦 0.026）")
    p.add_argument("--trot-period", type=float, default=OmniGaitConfig.trot_period_s, help="行走步态周期 (s，默认 %(default).2f)")
    p.add_argument("--duty-factor", type=float, default=OmniGaitConfig.duty_factor, help="支撑相占比（默认 %(default).2f）")
    p.add_argument("--ctrl-hz", type=float, default=100.0, help="步态控制指令刷新频率 (Hz，对标 USB 100Hz)")
    p.add_argument("--imu-delay-ms", type=float, default=6.0, help="模拟 IMU 通信延迟 (ms，对标 WtImu 2~5ms)")
    return p.parse_args()


def main() -> int:
    args = parse_args()
    if args.flat_stance and (args.compare_slip or args.drop_compare):
        raise SystemExit("等高试验请单独运行或配合 --compare-leveling")
    if args.level_experiment or args.compare_leveling:
        if not args.slick_floor or args.no_imu or args.compare_slip or args.drop_compare:
            raise SystemExit("调平试验需要 --slick-floor 和 IMU 闭环，请单独运行")
        if args.compare_leveling and args.foot_model != "mesh":
            raise SystemExit("调平对比需要 CAD 足垫网格")
    args.low_friction = args.slick_floor or args.low_friction or args.support_low_friction or args.previous_low_friction or args.legacy_low_friction
    if args.step_height is None:
        args.step_height = OmniGaitConfig.default_step_height(args.low_friction)
    cfg = OmniGaitConfig.usb_defaults(
        stand_height_m=args.stand_height,
        walk_height_m=args.walk_height,
        step_height_m=args.step_height,
        low_friction=args.low_friction,
        directional_compensation=not args.legacy_low_friction,
        support_compensation=not args.previous_low_friction,
        startup_compensation=not args.support_low_friction,
        slick_floor=args.slick_floor,
        trot_period_s=args.trot_period,
        duty_factor=args.duty_factor,
        imu_enabled=not args.no_imu,
    )
    if args.slick_floor and args.friction is None:
        args.friction = 0.04
    if args.grip_ratio is None:
        args.grip_ratio = max(1.0, 0.45 / args.friction) if args.slick_floor and args.friction > 0 else 3.0
    if args.friction is None and not args.compare_slip:
        args.friction = 0.15 if args.low_friction or args.grip_ratio > 1 else 1.0
    if args.friction is not None and (not math.isfinite(args.friction) or args.friction <= 0):
        raise SystemExit("摩擦系数必须为有限正数")
    if not math.isfinite(args.grip_ratio) or args.grip_ratio < 1.0:
        raise SystemExit("强弱摩擦比必须为有限数且至少为 1")
    if args.flat_stance and not args.compare_leveling:
        from tools.sim_leveling import flat_config
        cfg = flat_config(cfg)
    sim = DogH7MuJoCoSim(
        urdf_path=args.urdf,
        config=cfg,
        ctrl_hz=args.ctrl_hz,
        imu_delay_ms=args.imu_delay_ms,
        friction=args.friction if args.friction is not None else 1.0,
        grip_ratio=args.grip_ratio,
        foot_model=args.foot_model,
    )
    if args.compare_leveling:
        from tools.sim_leveling import compare_leveling
        return compare_leveling(sim, args.duration, flat_stance=args.flat_stance)
    if args.level_experiment:
        from tools.sim_leveling import FlatLevelingController, LevelingExperiment
        controller = FlatLevelingController if args.flat_stance else LevelingExperiment
        sim.controller = controller(cfg, sim.geom)
        sim.reset()
    if args.compare_slip:
        from tools.slip_benchmark import compare_slip
        return compare_slip(sim, args.friction, args.duration)
    if args.drop_compare and args.headless:
        return run_drop_compare_headless(sim)
    if args.headless:
        return run_headless(sim, args)
    return run_viewer(sim, args)


if __name__ == "__main__":
    raise SystemExit(main())
