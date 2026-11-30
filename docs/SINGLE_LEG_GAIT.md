# 右后腿单腿步态（PC USB CDC 控制 & RViz2 预览）

通过电脑端 Python 工具 [usb_leg_gait.py](../tools/usb_leg_gait.py) 和运动学模块 [leg_kinematics.py](../tools/leg_kinematics.py)，在**不修改 `DogH7` 六电机固件协议**的前提下，通过原生 USB FS CDC 以 50 Hz 周期向 STM32H7 下发右后腿（默认 `A/B/C`，也支持 `--motor-group def` 切换到 `D/E/F`）摆线步态位置+速度前馈指令，另一条腿自动保持启动时实测位置不动。

## 模型参数与电机映射

右后腿连杆尺寸取自 URDF 模型（Z 轴朝上、X 轴朝前）：

| 参数 | 数值 | 说明 |
| --- | --- | --- |
| 髋俯仰轴 X 位置 | `-274.0 mm` | `右后2_joint` 相对 `base_link` 的 X 坐标 |
| 大腿长度 $L_1$ | `180.0 mm` | `右后2_joint` 到 `右后3_joint`，URDF 零位沿 `-Z` 竖直向下 |
| 小腿有效长度 $L_2$ | `169.7 mm` | `右后3_joint` 到 `jiaoyh` 足端球心（URDF 零位 `dx=+166.35 mm, dz=-33.75 mm`，球半径约 `15.4 mm`） |
| 髋侧摆偏置 $L_{\text{hip}}$ | `-59.5 mm` | 足端球心相对 `右后1_joint` 侧摆轴的固定 Y 向偏置 |

右后腿三电机输出轴坐标与 URDF 关节映射（默认 `--motor-group abc`，若接在 4/5/6 号电机加 `--motor-group def`）：

| 电机 / CAN ID | 对应关节 | 软件限位 | 速度上限 | 零位与正向定义 |
| --- | --- | --- | --- | --- |
| `A` / 1 或 `D` / 4（外接 3:1） | 膝关节 (`右后3_joint`) | `0° ~ 90°` | `1.0 rad/s` | `0°` 小腿贴近大腿机械挡块，增大向下伸直（`q3_urdf = knee_zero_urdf_deg - angle`，默认 `+60°`） |
| `B` / 2 或 `E` / 5（1:1） | 大腿俯仰 (`右后2_joint`) | `0° ~ 90°` | `3.0 rad/s` | `0°` 大腿竖直向下，增大向后摆（`q2_urdf = -angle`） |
| `C` / 3 或 `F` / 6（1:1） | 髋侧摆 (`右后1_joint`) | `-35° ~ +35°` | `3.0 rad/s` | `0°` 腿面竖直，常规前后步态保持 `0°` |

> 若实机测得膝关节 `0°` 的机械挡块位置与 URDF 上限 `+60°` 存在偏差，可通过 `--knee-zero-urdf-deg` 微调。

## 推荐测试步骤

**实机运行前务必先将机器狗架空固定在测试架上**，并确认已烧录六电机 `Debug` / `Release` 固件且已完成 `ZEROA`～`ZEROF` 零位标定。

### 1. 离线预演与 ROS 2 RViz2 3D 实时动画（无需接板子）

```bash
cd /home/acheng/STM32Code/DogH7

# 终端数值校验 + 输出曲线图
python3 -B tools/usb_leg_gait.py --dry-run --plot gait_preview.png

# ROS 2 RViz2 加载 URDF 模型实时观看右后腿步态
bash scripts/rviz_leg_gait.sh
```

### 2. 静态站立核对零位与方向

```bash
python3 -B tools/usb_leg_gait.py --device /dev/ttyACM0 --stand-only --init-speed 0.2 --stand-hold-s 5
# 如果右后腿接在 D/E/F（4/5/6 号电机），加上 --motor-group def：
python3 -B tools/usb_leg_gait.py --device /dev/ttyACM0 --motor-group def --stand-only --init-speed 0.2 --stand-hold-s 5
```

程序会先发 `QZ` 检查全部 6 台电机在线且无故障，然后以 `0.2 rad/s` 缓慢移动右后腿到中性站立姿态（默认 `stand_x=0 mm, stand_z=-250 mm`，约膝 `49.7°`、大腿 `42.8°`、侧摆 `0°`），保持 5 秒后自动发送 `SZ` 停稳。

### 3. 运行右后腿摆线步态

```bash
# 先用小幅慢速试跑 2 个周期
python3 -B tools/usb_leg_gait.py --device /dev/ttyACM0 \
  --stride-mm 40 --height-mm 20 --stand-z-mm -250 --period 3.5 --cycles 2

# 正常默认步态：步长 80 mm、抬腿 40 mm、站高 -250 mm、周期 3.0 s、走 3 个周期
python3 -B tools/usb_leg_gait.py --device /dev/ttyACM0 --cycles 3

# 持续踏步（随时按 Ctrl+C 安全发送 SZ 停止）
python3 -B tools/usb_leg_gait.py --device /dev/ttyACM0 --cycles 0
```

## 安全机制

- **启动前检**：自动检测是否为单电机 `Motor1Calibration` 固件（若是则直接拒绝运行）；要求六轴 `QZ` 反馈新鲜、`enabled=ON` 且 `faults=NONE`。
- **另一条腿保护**：未运动的那条腿默认锁在 `QZ` 读到的当前角度，不主动拉回 0°；如需手动指定，可传 `--hold-other 角度1,角度2,角度3`。
- **异常与中断保护**：运行中若收到板端 `ERR ...`、任意轴出现故障 / `STALE` / `NO_DATA`、或用户按下 `Ctrl+C`，都会立即在 `finally` 中发送 `SZ` 停止全部轨迹并保持位置。
