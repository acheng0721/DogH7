# DogH7 上位机控制包（DogH7_6）

给接手做 **DJI 遥控器控制** 的同学准备的精简上手说明。  
本套程序运行在 Linux + Python 3（仅用标准库，无需安装第三方依赖），通过 **USB CDC 虚拟串口**（`/dev/ttyACM*`）和 STM32H743 下位机通信，控制 12 台关节电机并接收电机 + IMU 实时反馈。

---

## 一、先 1 分钟跑通（验证链路正常）

1. **连接 USB**：插上 STM32H7 的 USB 接口，关闭其他串口助手，查看设备号：
   ```bash
   ls /dev/ttyACM*
   ```
   *(若提示无权限，执行 `sudo usermod -aG dialout "$USER"` 后重新登录，或参考 `scripts/70-dogh7-usb.rules`。)*

2. **查询 12 轴状态**（确认 12 台电机全是 `enabled=ON`、`faults=NONE`）：
   ```bash
   python3 -B tools/usb_motor.py --device /dev/ttyACM0 --command QZ
   ```

3. **架空测试站立 & 全向步态**（首次务必先让机器狗四脚悬空）：
   ```bash
   # 先测试平滑站立
   ./scripts/run_dog_stand.sh --device /dev/ttyACM0 --hold-s 3

   # 再启动键盘遥控全向步态（w/s 前后, a/d 横移, q/e 转向, t 原地踏步, 空格回站姿, Esc 退出并请求保持，电机仍可能使能）
   ./scripts/run_dog_omni.sh --device /dev/ttyACM0 --interactive
   ```

**重上电后先发 `QZ` 核对角度。** 本机 12 轴固件在初始空闲阶段检查四膝一致的上电偏移。若触发补偿，查询会显示 `KNEE_BOOT`，仅当次上电有效。若仍然越界或读数与实际姿态不符，暂停起身，勿在站姿标零。详见[冷启动检查](docs/USB_MOTOR_CONTROL.md#冷启动时核对四膝角度)。

全向控制默认静站和行走均为前后腿等高 245 mm。起身从实测角度平滑过渡，常规模式起步时在 1.2 秒内逐渐增加抬脚高度，按空格收步回到同一站姿。松开方向键后会继续运动。

全向程序足端中心向后偏移 20 mm、向外偏移 5 mm，静站四膝目标约 +11.62°。独立站立脚本仍为 285 mm。现有固件的上电偏移补偿未覆盖 245 mm 站姿，断电重启后先用 QZ 核对反馈，若越界则暂停起身。

键盘前进 0.145 m/s，后退 0.16 m/s，横移 0.12 m/s，转向 0.45 rad/s。步态周期 0.80 秒，支撑相占比 52%，抬脚高度 28 mm。追加 `--step-height 0.032` 可对照上一版 32 mm 抬脚高度。行走高度指前后两对腿中较高的一对。摆腿水平轨迹使用三次 Hermite 插值，起落脚时衔接支撑段的水平速度。要对比前低后高姿态，追加 `--stand-height 0.240 --rear-height-offset-mm 10 --walk-height 0.250`。

膝关节软件下限为 −25°。全向规划器根据每条腿的足端水平位置计算最大下探距离，膝角目标不低于 −19°，预留至少 6°。如果手动设置的站高或后腿偏移让静站膝角低于 −19°，程序会在连接设备前提示并退出。旧参数 `--stand-height 0.305` 会触发这项检查，去掉该参数即可使用新的默认高度。

实际角度受齿轮间隙和负载影响。若使用新齿轮，请在起步前确认固件的膝关节零位与实机标定相符，新版 12 轴固件将驱动器零位映射为 +65°。

参考包说明中的慢步示例可在启动时追加 `--trot-period 1.2 --duty-factor 0.56`。这两个参数仅覆盖本次运行的步态周期和支撑相占比。

### 前进与后退不对称时如何记录

启用 IMU 时，每次从静站起步都会锁定当时的朝向。行走中自动纠偏，主动转向时更新目标。按空格后等四腿收步站稳，再开始下一段，程序会重新锁定朝向。直接从前进切换到后退且未站稳时沿用原目标。无需为改变朝向按 `0`，该键还会重置横滚和俯仰参考。日志中 `yaw_target_deg` 为目标航向，`yaw_correction_rad_s` 为自动纠偏角速度。

确认已固定机身并准备好独立断电开关。用上面的全向命令启动，核对终端显示 `前/后站高=245/245mm`，等待 IMU 归零。两组对角腿分别是 FL 左前与 RR 右后、FR 右前与 RL 左后。IMU 会动态调平，实际高度差会随姿态变化。

确认动作正常后，按 `s` 短暂后退，按空格收步，站稳后再按 `w` 短暂前进，按空格收步。方向键松开不会自动停。若出现跛行、拖脚或失稳，立即停止测试，无需为凑齐数据继续行走。正常测试后按 Esc 退出。发生板端过扭矩保护时遵循第四节的缓降处理。

- 全向实机程序每次启动自动新建 `logs/omni_日期_时间_微秒.csv`，启动和退出时显示路径。默认在后台每约 0.25 秒刷新文件。可用 `--log-csv 新文件名.csv` 指定文件，已有同名文件时会在运动前退出。用 `--no-log` 可关闭记录，`--dry-run` 不创建日志。
- `CONFIG` 保存启动参数，`CMD` 记录发送目标，`FB` 保存同一板端时间戳的 12 轴反馈及接收时最近发送的目标，`END` 记录退出原因和队列丢弃行数。按 `segment`、`stage` 区分前进、后退、收步和静站。速度字段为指令及其平滑值，IMU 数据对应控制计算时刻。
- 全向程序按电机侧转速绝对值报警。膝关节 A/D/a/d 为 9.0 rad/s，大腿 B/E/b/e 和髋侧摆 C/F/c/f 均为 3.0 rad/s。CSV 中的 speed 字段保留关节侧速度，膝关节乘 3 换算到电机侧。超出阈值时终端提示并写入 SPEED_WARN，持续超速只报一次。报警不会限速或停机，原有扭矩保护保持不变。
- SPEED_WARN 的 detail 包含轴、转速绝对值、阈值、板端时间和来源。source=host 表示上位机根据 USB 反馈判断，可能漏掉采样间的尖峰。source=stm32 表示固件从 CAN 反馈捕获了超速。关闭日志时仍会显示终端报警。
- 下列命令只读日志，可在退出后运行。摘要列出超速报警，按方向和腿别统计横滚、俯仰、扭矩及足端和关节的平均绝对偏差。足端高度由关节角度反算，参考系是机身。摆动和支撑为计划相位，未测量实际触地时刻。偏差含通信和电机响应延迟，不能单凭此数值断定机械故障。

```bash
python3 -B tools/omni_log.py
# 查看指定的记录时，在命令后加 CSV 路径
```

---

## 二、USB 控制协议（ASCII 文本，极简）

- **通信方式**：USB CDC 虚拟串口（忽略波特率），纯 ASCII 字符串。
- **帧结束符**：每条指令必须以大写 **`Z`** 结尾（不需要加 `\r\n`）。

### 1. 12 轴编号与角度限位

下位机已统一换算为 **输出轴（URDF）角度（单位：度）**，直接发角度即可，无需自己处理减速比和电机正反转：

| 腿 | 膝关节（3:1，限位 `-25° ~ +65°`） | 大腿（1:1，限位 `-90° ~ 0°`） | 髋侧摆（1:1，限位 `-90° ~ +90°`） |
| --- | :---: | :---: | :---: |
| **FL 左前** | `A` (id=1) | `B` (id=2) | `C` (id=3) |
| **FR 右前** | `D` (id=4) | `E` (id=5) | `F` (id=6) |
| **RL 左后** | `a` (id=7) | `b` (id=8) | `c` (id=9) |
| **RR 右后** | `d` (id=10) | `e` (id=11) | `f` (id=12) |

> 方向定义：膝关节越大越折紧（`+65°` 贴紧大腿）；大腿 `0°` 竖直向下、负值向后摆；侧摆 `0°` 竖直、正值向外撇。

### 2. 最常用的 3 条指令

| 指令 | 格式 / 示例 | 作用 |
| --- | --- | --- |
| **查询状态** | `QZ` | 立即回传 12 台电机角度/速度/扭矩/温度 + IMU 姿态 |
| **急停保持** | `SZ` | 停止运动并在**当前位置锁住**（电机保持使能不砸地；同时用于解除超扭矩锁存） |
| **12 轴角度控制（主控）** | `AL14.0BL-49.0CL1.2DL14.0EL-49.0FL1.2aL14.0bL-49.0cL1.2dL14.0eL-49.0fL1.2Z` | **100 Hz 流式发送** 12 轴目标角度；必须一次发齐全部 12 轴且都在限位内 |

*(底层为纯 MIT PD 控制：膝 `Kp=12.0 / Kd=0.44`，大腿与髋 `Kp=90.0 / Kd=4.0`，速度前馈为 `0`。更全的指令如单轴调零、匀速模式见 `docs/USB_MOTOR_CONTROL.md`。)*

### 3. 下位机回传格式（100 Hz 自动推送）

每组回传包含 **12 行电机数据 + 1 行 IMU 数据**：

```text
[34878 ms] A(id=1) angle=+14.10 deg | speed=+0.002 rad/s | torque_motor=-0.120 Nm | temp=28 C | enabled=ON | status=0x0001 | faults=NONE | age=4 ms
...（共 A~F, a~f 12 行）
[34878 ms] IMU roll=-1.92 deg | pitch=+1.70 deg | yaw=+0.15 deg | gyro_x=+0.005 rad/s | gyro_y=-0.002 rad/s | gyro_z=+0.000 rad/s | age=5 ms | accel_x=-0.048 g | accel_y=+0.020 g | accel_z=+1.019 g
```

**常见错误回复**：
- `ERR FORMAT`：指令格式不对或少轴
- `ERR RANGE`：目标角度超出软限位
- `ERR POS_LIMIT <轴>`：该轴实际角度超出限位超过 `5°`
- `ERR TORQUE <轴>`：该轴触发过扭矩缓降保护（见第四节安全说明）

---

## 三、接入 DJI 遥控器的推荐方式

最省事的做法是**直接复用现成的全向步态 + IMU 自平衡控制器**，你只需要把 **DJI 遥控器的摇杆通道 → 速度指令 `(vx, vy, wz)`** 接进去，完全不用重写运动学和串口协议。

### 1. 建议的摇杆 & 拨杆映射

先将 DJI 遥控（DBUS/SBUS，原始 `364 ~ 1684`，中值 `1024`）归一化到 `[-1.0, +1.0]`，加 **`±0.05` 死区**：

| 遥控通道 | 映射目标 | 推荐安全范围 | 正方向含义 |
| --- | --- | --- | --- |
| 左摇杆上下 | `vx` | `-0.14 ~ +0.14 m/s` | 往前推 = 前进（`+X`） |
| 左摇杆左右 | `vy` | `-0.105 ~ +0.105 m/s` | 往左推 = 左横移（`+Y`） |
| 右摇杆左右 | `wz` | `-0.40 ~ +0.40 rad/s` | 往左推 = 原地左转（`+Z`） |
| 三段拨杆 S1 | 模式切换 | 下=急停(`SZ`) / 中=站立保持 / 上=允许行走 | 切回中档自动收步回站姿 |
| 三段拨杆 S2（可选） | 辅助功能 | 上=原地踏步(`always_trot=True`) / 中=正常 | 调试踏步相位用 |

### 2. 代码接入位置（改一个文件就能跑）

核心模块已经解耦好：
- `tools/omni_gait_controller.py`：全向步态规划 + 逆运动学 + IMU 姿态闭环
- `tools/usb_dog_stand.py`：USB 串口收发、12 轴反馈 & IMU 解析、安全监控
- `tools/usb_dog_omni.py`：完整 100 Hz 主循环（参考其键盘遥控循环，把 `key_ctx.read_key()` 替换成读你的 DJI 遥控最新 `(vx, vy, wz, mode)` 即可）

极简调用结构示例：

```python
from tools.omni_gait_controller import OmniGaitConfig, OmniGaitController, OmniVelocityCmd
from tools.usb_dog_stand import TwelveAxisReader, UsbCdcPort, send_twelve_axis_pd, validate_twelve_angles
from tools.usb_dog_omni import build_tared_imu_state, joint_dict_to_twelve_tuple

ctrl = OmniGaitController(OmniGaitConfig.usb_defaults(
    stand_height_m=0.245, rear_height_offset_m=0.0, walk_height_m=0.245))
# ...完成平滑站起与 IMU 零偏归零（直接参考 tools/usb_dog_omni.py 第 430~526 行）...

# 100 Hz 主循环中：
cmd = OmniVelocityCmd(vx_m_s=rc_vx, vy_m_s=rc_vy, wz_rad_s=rc_wz)
out = ctrl.step(dt_s=0.01, cmd=cmd, imu=imu_state, always_trot=rc_trot)
angles_12 = validate_twelve_angles(joint_dict_to_twelve_tuple(out.joint_deg))
send_twelve_axis_pd(link, angles_12)
```

*(如果你有自己的步态 / RL 控制器，也可以直接绕过 `OmniGaitController`，以 100 Hz 往串口写 `AL...fL...Z` 帧即可。)*

---

## 四、安全注意事项（交接必看）

1. **过扭矩缓降保护**：下位机默认限制 **膝 A/D/a/d `≤ 11.5 Nm`、大腿 `≤ 28.0 Nm`、髋 `≤ 18.0 Nm`**（连续 `≥ 60 ms` 触发 0.80 s 退刚度 + 纯阻尼缓降，防止机身直接砸地）。收到 `ERR TORQUE` 时**不要立刻发 `SZ`**，等机器狗落稳后再发 `SZ` 解除锁存。
2. **遥控断连保护**：请务必在你的遥控接收端加超时判断——超过 **`200 ms`** 没收到 DJI 遥控帧时，立刻把 `vx/vy/wz` 归零回站姿，不要保持最后一次速度继续狂奔。
3. **先平滑站立再走**：上电后不要直接把步态目标角发给电机，先像 `usb_dog_omni.py` 那样用 `0.25 rad/s` 慢速插值到标称站姿并静站归零 IMU 偏置，再开启遥控。
4. **先架空后落地**：每次改遥控映射或步态参数，先在测试架上悬空验证前后/左右/转向方向正确，再放地面测试。

---

## 五、目录速查 & 离线自检

- `tools/usb_dog_omni.py`：全向步态 + IMU 融合主控（接 DJI 遥控主要参考它）
- `tools/omni_gait_controller.py`：纯 Python 步态与运动学核心
- `tools/usb_dog_stand.py`：串口收发、反馈/IMU 解析、12 轴平滑站立
- `tools/usb_motor.py`：命令行发单条协议指令（如 `QZ`、`SZ`）
- `tools/mujoco_dogh7.py`：可选 MuJoCo 物理仿真（需另配 `robot.urdf` 与 `mujoco`）
- `docs/USB_MOTOR_CONTROL.md`：完整下位机通信协议明细

离线自检（不连硬件，全部应显示 `OK`）：
```bash
python3 -B -m unittest discover -s tests
./scripts/run_dog_omni.sh --demo --dry-run
```

## 六、低摩擦步态仿真

在上位机目录运行以下命令。需要 MuJoCo、NumPy 和 URDF 模型，模型路径可用 `--urdf` 指定。

```bash
./scripts/run_mujoco_sim.sh --compare-slip > build/slip_comparison.csv
./scripts/run_mujoco_sim.sh --low-friction --headless --vx 0.145 --duration 6.4
./scripts/run_dog_omni.sh --low-friction --demo --dry-run
```

批量对比输出常规步态（`base`）、上一版低摩擦步态（`low`）、方向优化步态（`optimized`）、支撑补偿步态（`support`）、起步优化步态（`startup`）和低抓地力步态（`slick`）。默认测试摩擦系数 1.0、0.25、0.15 和 0.08。每个方向先静站 0.8 秒，再行走 6.4 秒。可用 `--friction 0.15` 限定单档，或用 `--imu-delay-ms 20` 测试反馈延迟。单次方向摩擦仿真默认使用弱方向摩擦系数 0.15。

`slip_mm` 是四脚接触点在法向力达到 5 N 时的切向速度积分之和，包含起步阶段。该指标计入足端转动，单位为毫米。`loaded_slip_mm_s` 按累计承重时间归一化。`vx_m_s`、`vy_m_s` 是整段行走的世界坐标平均速度。

低摩擦模式使用 26 mm 抬脚高度，提前摆腿中段的水平运动，延后抬脚最高点，并将横滚和俯仰角速度反馈增益调整为默认值的 62.5%。上位机与仿真共用步态规划器。

### 前进和左移优化

仿真和上位机都使用 `--low-friction` 启用方向优化。低摩擦模式根据平滑后的速度指令调整摆腿轨迹，前进和左移时提前水平摆动、推迟抬脚最高点，增强航向保持。航向比例增益随指令从默认 0.50 平滑增加到 0.80，转向时逐渐退出补偿。后退和右移使用原低摩擦轨迹。在默认 0.80 秒周期下，前进支撑相从 52% 增至 54.5%，足端轨迹中心后移 3 mm。左移支撑相增至 56%，足端轨迹中心右移 12 mm。补偿随速度指令平滑变化，斜行时按方向混合，收步时回到原始站姿。

前进和左移从静止起步时，初始步态相位为 0.05，抬脚渐增时间由 1.2 秒缩短至 0.45 秒。首步加速度上限提高 25%，随后恢复常规上限。行走中的换向沿用当前相位。

可用 `--support-low-friction` 对比上一版支撑补偿，`--previous-low-friction` 运行早期方向优化，或用 `--legacy-low-friction` 运行初版低摩擦模式。

```bash
./scripts/run_mujoco_sim.sh --low-friction --headless --vy 0.12 --duration 6.4
./scripts/run_dog_omni.sh --interactive --low-friction --dry-run
```

### 足垫形状与方向摩擦

默认使用 `--foot-model mesh`。MuJoCo 根据 URDF 网格的凸包计算接触，保留足垫的弧面、宽度和安装方向。左前足缺少碰撞网格时采用同一连杆的外观网格。

`--friction` 设置弱方向的摩擦系数，`--grip-ratio` 设置强弱比。默认 0.15 和 3 倍是用于复现方向差异的假设，需通过实测标定。接触点相对地面的滑动速度投影到机身水平坐标系。足端向后或向右滑时摩擦较弱，对应前进或左移时的推地动作。反方向摩擦较强。斜向滑动按各方向速度平方占比混合，接近零速时平滑过渡。该模型近似描述滑动摩擦，未模拟橡胶形变和静摩擦滞回。

```bash
./scripts/run_mujoco_sim.sh --compare-slip --friction 0.15 --grip-ratio 3 > build/pad_compare.csv
./scripts/run_mujoco_sim.sh --foot-model sphere --grip-ratio 1 --friction 0.15 --compare-slip
```

`travel_ratio` 为沿指令方向的平均速度与目标速度之比，包含起步阶段。较高的行进效率仍可能伴随较大的累计滑移。对比时同时查看 `slip_mm`、`travel_ratio` 和 `yaw_deg`。

### 低抓地力地面

`--slick-floor` 用于测试弱方向抓地力明显下降的情况。单次仿真默认弱方向摩擦系数为 0.04，强方向为 0.45。可用 `--friction` 和 `--grip-ratio` 覆盖。此组合是压力测试条件，实机摩擦系数仍需标定。

上位机使用 `--interactive --slick-floor`，默认开启 IMU。启动时确认显示“瓷砖调平已开启”。前后腿静站和行走均为 245 mm。前进仍为 0.145 m/s，满速支撑相 56%，标称抬脚 24 mm，轨迹中心相对髋关节后偏 27 mm。

后退和左移根据横滚慢分量修正两只后脚的摆动高度，每侧最多 6 mm。后退满速支撑相 57.5%，最后一步保留抬脚修正到落地。左移满速支撑相 54.5%，纵向半步幅补偿 2.45 mm。手动修改 `--duty-factor` 时以指定的基础占空比为准。关闭 IMU 时退出这套调平。

复现视频测试时，按 S 后退，按空格等四脚停稳，再按 A 左移，最后按空格收步。方向键松开后仍持续运动。日志默认写入 `logs/omni_*.csv`。仿真回放使用 `python -m tools.tile_replay`（需要 MuJoCo 环境），其 `candidate` 复用本版上位机控制器，`current` 保留上一版 245 mm 等高调平作对照。

```bash
./scripts/run_mujoco_sim.sh --slick-floor --compare-slip > build/slick_floor_compare.csv
./scripts/run_mujoco_sim.sh --slick-floor --flat-stance --compare-leveling > build/flat_comparison.csv
./scripts/run_dog_omni.sh --interactive --slick-floor --dry-run
./scripts/run_dog_omni.sh --interactive --slick-floor
```

前两条仿真命令保留早期低摩擦和等高调平的对比。验证本版后退及左移请使用瓷砖回放。
