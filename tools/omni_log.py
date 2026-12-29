"""Session CSV for the omni controller. Run directly to inspect the latest session."""
import argparse
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import queue
import sys
import threading
import time

from omni_gait_controller import LEG_ORDER, LEG_SPECS, fk_leg_base
from usb_dog_stand import MOTOR_SPEED_WARN_RAD_S, StandDiagnosticsLogger
from usb_motor import AXES

LOG_DIR = Path(__file__).resolve().parents[1] / "logs"
MOTION_FIELDS = (
    "vx_m_s", "vy_m_s", "wz_rad_s", "smooth_vx_m_s", "smooth_vy_m_s", "smooth_wz_rad_s",
    "phase", "imu_enabled", "imu_mcu_ms", "imu_age_ms", "roll_deg", "pitch_deg", "yaw_deg",
    "raw_roll_deg", "raw_pitch_deg", "raw_yaw_deg", "gx_rad_s", "gy_rad_s", "gz_rad_s",
    *(f"{leg}_{field}" for leg in LEG_ORDER for field in ("stance", "x_mm", "y_mm", "z_mm")),
    "yaw_target_deg", "yaw_correction_rad_s",
)
COLUMNS = (*StandDiagnosticsLogger.COLUMNS, *(f"speed_{ax}_rad_s" for ax in AXES),
           "segment", *MOTION_FIELDS, "detail")


def motion_stage(cmd, always_trot, out):
    if sum(bool(v) for v in (cmd.vx_m_s, cmd.vy_m_s, cmd.wz_rad_s)) > 1:
        return "combined"
    if cmd.vx_m_s:
        return "forward" if cmd.vx_m_s > 0 else "backward"
    if cmd.vy_m_s:
        return "left" if cmd.vy_m_s > 0 else "right"
    if cmd.wz_rad_s:
        return "turn_left" if cmd.wz_rad_s > 0 else "turn_right"
    if always_trot:
        return "trot"
    return "settling" if out.is_trotting or abs(out.height_shift_m) > 1e-9 else "stand"


class OmniLogger:
    """Never wait for disk in the control loop. FB carries the last transmitted target."""

    def __init__(self, args):
        name = datetime.now().strftime("omni_%Y%m%d_%H%M%S_%f.csv")
        self.path = Path(args.log_csv).expanduser().absolute() if args.log_csv else LOG_DIR / name
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.t0 = time.monotonic()
        self.stage = "init"
        self.segment = 0
        self.motion = ("",) * len(MOTION_FIELDS)
        self.cmd = ("",) * len(AXES)
        self.last_tx = None
        self.pending = queue.Queue(maxsize=2048)
        self.dropped = 0
        self.error = None
        self.thread = threading.Thread(target=self._write, daemon=True, name="omni-csv")
        self.handle = self.path.open("x", newline="", encoding="utf-8")
        try:
            self.writer = csv.writer(self.handle)
            self.writer.writerow(COLUMNS)
            config = dict(vars(args), motor_speed_warn_rad_s=MOTOR_SPEED_WARN_RAD_S)
            self.writer.writerow(self._row("CONFIG", self.t0, detail=json.dumps(config, ensure_ascii=False)))
            self.handle.flush()
            self.thread.start()
        except BaseException:
            self.handle.close()
            raise
        print(f"全向日志 {self.path}", flush=True)

    def _write(self):
        try:
            with self.handle:
                deadline = time.monotonic() + 0.25
                while True:
                    try:
                        row = self.pending.get(timeout=max(0, deadline - time.monotonic()))
                    except queue.Empty:
                        row = ()
                    if row is None:
                        break
                    if row:
                        self.writer.writerow(row)
                    if time.monotonic() >= deadline:
                        self.handle.flush()
                        deadline = time.monotonic() + 0.25
        except (OSError, csv.Error) as exc:
            self.error = exc
            print(f"日志写入失败，控制仍运行 {exc}", file=sys.stderr, flush=True)

    def _row(self, event, now, mcu="", interval="", age="", feedback=None, detail=""):
        data = feedback if feedback is not None else ("",) * (3 * len(AXES))
        return (event, self.stage, round((now - self.t0) * 1000, 3), mcu, interval, age,
                *self.cmd, *data, self.segment, *self.motion, detail)

    def _emit(self, row):
        if self.error is None:
            try:
                self.pending.put_nowait(row)
            except queue.Full:
                self.dropped += 1

    def set_stage(self, stage):
        if stage != self.stage:
            self.stage = stage
            self.segment += 1

    def set_motion(self, cmd, always_trot, out, imu, raw, enabled):
        self.set_stage(motion_stage(cmd, always_trot, out))
        smooth = out.cmd_smoothed
        attitude = ("",) * 11
        if raw is not None and raw.ok:
            attitude = (raw.mcu_ms, raw.age_ms, math.degrees(imu.roll_rad), math.degrees(imu.pitch_rad),
                        math.degrees(imu.yaw_rad), raw.roll_deg, raw.pitch_deg, raw.yaw_deg,
                        raw.gyro_x_rad_s, raw.gyro_y_rad_s, raw.gyro_z_rad_s)
        self.motion = (
            cmd.vx_m_s, cmd.vy_m_s, cmd.wz_rad_s, smooth.vx_m_s, smooth.vy_m_s, smooth.wz_rad_s,
            round(out.gait_phase, 6), int(enabled), *attitude,
            *(value for leg in LEG_ORDER for value in
              (int(out.in_stance[leg]), *(round(v * 1000, 3) for v in out.foot_pos_base[leg]))),
            math.degrees(out.yaw_target_rad) if enabled else "", out.yaw_correction_rad_s,
        )

    def log_cmd(self, now, angles):
        dt = "" if self.last_tx is None else round((now - self.last_tx) * 1000, 3)
        self.last_tx = now
        self.cmd = tuple(round(a, 2) for a in angles)
        self._emit(self._row("CMD", now, interval=dt))

    def log_speed_warning(self, now, message):
        self._emit(self._row("SPEED_WARN", now, detail=message))

    def log_fb_block(self, now, snapshot):
        axes = [snapshot[ax] for ax in AXES]
        values = tuple(getattr(fb, attr) if fb.ok else ""
                       for attr in ("angle_deg", "torque_nm", "speed_rad_s") for fb in axes)
        self._emit(self._row("FB", now, mcu=axes[0].mcu_ms, age=max(fb.age_ms for fb in axes),
                             feedback=values))

    def close(self, reason):
        # Called only after the serial port is closed. Bound the wait even on a stalled disk.
        try:
            if self.error is None:
                self.pending.put(self._row("END", time.monotonic(),
                                           detail=f"{reason} | dropped={self.dropped}"), timeout=1)
                self.pending.put(None, timeout=1)
                self.thread.join(timeout=2)
        except queue.Full:
            pass
        if self.thread.is_alive() or self.error or self.dropped:
            print(f"日志可能不完整 {self.path}，丢弃 {self.dropped} 行，写入错误 {self.error}", file=sys.stderr)
        else:
            print(f"日志已保存 {self.path}", flush=True)


def leg_errors(row, stats):
    # The firmware does not echo a command ID. Compare with the latest sent target
    # at host reception, not a time-aligned servo error or measured floor contact.
    for leg, spec in LEG_SPECS.items():
        axes = (spec.axis_knee, spec.axis_hip_pitch, spec.axis_hip_roll)
        if not all(row[f"act_{ax}_deg"] for ax in axes):
            continue
        angles = [float(row[f"act_{ax}_deg"]) for ax in axes]
        z_mm = 1000 * fk_leg_base(leg, *angles)[2]
        dz = abs(z_mm - float(row[f"{leg}_z_mm"]))
        phase = "stance" if row[f"{leg}_stance"] == "1" else "swing"
        bucket = stats.setdefault((leg, phase), [0, 0.0, 0.0, 0.0, 0.0])
        bucket[0] += 1
        bucket[1] += dz
        for i, ax in enumerate(axes):
            bucket[i+2] += abs(angles[i] - float(row[f"cmd_{ax}_deg"]))


def print_leg_errors(stats):
    print("  各腿平均绝对偏差（含通信延迟）  足端 Z mm / 膝、大腿、髋角度 °")
    for leg in ("FL", "RR", "FR", "RL"):
        parts = []
        for phase, name in (("swing", "摆动"), ("stance", "支撑")):
            bucket = stats.get((leg, phase))
            if bucket:
                z, knee, thigh, hip = (total / bucket[0] for total in bucket[1:])
                parts.append(f"{name} {z:.1f} / {knee:.2f}, {thigh:.2f}, {hip:.2f}")
        print(f"  {leg}  " + "  |  ".join(parts))


def summarize(path):
    """Report command segments without interpreting target velocities as actual body motion."""
    print(path)
    groups = {}
    end = "未见结束记录，日志可能不完整"
    with path.open(encoding="utf-8", newline="") as handle:
        for row in csv.DictReader(handle):
            if None in row.values():  # A partial final row can remain after an interrupted write.
                continue
            if row["event"] == "CONFIG":
                cfg = json.loads(row["detail"])
                front = 1000 * cfg["stand_height"]
                print(f"前/后标称站高 {front:g}/{front + cfg['rear_height_offset_mm']:g} mm")
                if "walk_height" in cfg:
                    print(f"行走标称高度 {1000 * cfg['walk_height']:g} mm，步态周期 {cfg['trot_period']:g} s")
            if row["event"] == "END":
                end = row["detail"]
            if row["event"] == "SPEED_WARN":
                print(f"电机超速 {row['host_t_ms']} ms {row['stage']} {row['detail']}")
            if row["event"] != "FB" or row["stage"] not in ("forward", "backward"):
                continue
            key = (row["segment"], row["stage"], row["vx_m_s"])
            t = float(row["host_t_ms"]) / 1000
            g = groups.setdefault(key, dict(start=t, pitch=0, roll=0, torques={}, count=0, legs={}))
            g["stop"] = t
            g["count"] += 1
            leg_errors(row, g["legs"])
            if row["pitch_deg"]:
                g["roll"] = max(g["roll"], abs(float(row["roll_deg"])))
                g["pitch"] = max(g["pitch"], abs(float(row["pitch_deg"])))
                g["imu"] = True
            for ax in AXES:
                val = row[f"tq_{ax}_nm"]
                if val:
                    g["torques"][ax] = max(g["torques"].get(ax, 0), abs(float(val)))
    for (number, stage, vx), g in groups.items():
        label = "前进" if stage == "forward" else "后退"
        peaks_deg = f"{g['roll']:.2f}°/{g['pitch']:.2f}°" if g.get("imu") else "无数据"
        peaks = []
        for joint, axes in zip(("膝", "大腿", "髋"), ("ADad", "BEbe", "CFcf")):
            available = [ax for ax in axes if ax in g["torques"]]
            if available:
                ax = max(available, key=g["torques"].get)
                peaks.append(f"{joint} {ax}={g['torques'][ax]:.2f}")
        print(f"第 {number} 段 {label} {g['start']:.2f}–{g['stop']:.2f}s 指令 {vx} m/s "
              f"反馈 {g['count']} 帧 | 横滚/俯仰绝对峰值 {peaks_deg} | 扭矩绝对峰值 Nm {'  '.join(peaks)}")
        print_leg_errors(g["legs"])
    if not groups:
        print("未记录到单独前进或后退的反馈帧")
    print(end)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="离线查看全向日志，默认读取最近一次自动保存的 CSV")
    parser.add_argument("path", nargs="?", type=Path)
    options = parser.parse_args()
    path = options.path or max(LOG_DIR.glob("omni_*.csv"), default=None)
    if path is None:
        parser.error(f"{LOG_DIR} 中还没有全向日志")
    summarize(path)
