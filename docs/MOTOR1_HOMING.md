# 1 号电机扭矩测试与机械寻零

当前单电机标定配置使用外接 3:1 减速机构，电机转 3 圈，输出轴转 1 圈。
在空行程以 0.3 rad/s 测量正常运行扭矩，根据稳定运行的峰值手动设定阈值 T。
机械寻零先缓升到设定速度。确认电机已向负方向起步，并且实际从起点走满 5° 后，才用 T 判触零。首次超过 T 时记录实际角度，并在同一控制周期停止运动输出。

## 固件与接线

六台电机可以继续接在同一条 CAN FD 总线上。`Motor1Calibration` 只初始化、使能、控制和监测 ID=1。
每 5 ms 发送 ID=0x20、64 字节广播，第 1 槽用于 1 号，其余七槽为中性编码。
正常 Debug / Release 保持六电机控制，A/D 外接减速比为 3。

```bash
bash /home/acheng/STM32Code/DogH7/scripts/flash.sh Motor1Calibration
```

VS Code 选择 `Motor 1 Calibration with OpenOCD`，使用 `build/Motor1Calibration/DogH7.elf`。
上电不会自行运动。发送 `QZ` 可核对固件：

```text
MODE MOTOR1_CALIBRATION
CAL A gear=+3.000 | auto_zero=OFF | home_v_max=0.300 rad/s | logic=STOP_ON_CONTACT | home_arm_deg=5.00 | done=NEUTRAL
```

## 空载采用 0.3 rad/s 测正常运动扭矩

在有足够空行程、远离挡块的位置，通过 CuteCom 等串口工具发送：

```text
VA-0.3Z
```

输出轴速度参考为 −0.30 rad/s，电机侧速度参考为 −0.90 rad/s。串口的 `speed` 和 `cmd_v` 均使用输出轴速度。

反方向使用 `VA0.3Z`。这两条是普通速度命令，遵守 0～85° 软件限位。需要停止时发送 `SZ`，普通速度模式会保持当前位置。
若当前角度低于 −5° 或高于 90°，正负向速度、位置指令和 `HAT` 都会报 `ERR POS_LIMIT A`。在 5° 余量内可以按指定速度回到 0～85°，向外的速度指令停止推进。触发保护后撤掉主动保位，恢复到余量内后需重新发送运动指令。`SZ`、`QZ` 和手动设零仍可用。

执行运动指令期间，约每 20 ms 用新鲜 CAN 反馈打印实际角度、速度、电机侧扭矩和本次峰值。同一帧只打印一次。`SZ`、自动寻零完成或运动结束并停稳后，周期日志停止。

```text
[1000 ms] TORQUE A angle=+5.00 deg | speed=-0.300 rad/s | torque_motor=+0.200 Nm | peak_abs=+0.350 Nm
```

- `torque_motor` 是有符号的电机侧反馈扭矩，单位 Nm；判断阈值时使用绝对值。
- `peak_abs` 是本次运动开始以来的最大扭矩绝对值，每条正常 CAN 反馈都更新，
  包括两次 USB 打印之间的峰值；新的有效运动指令会重新开始统计。
- `QZ` 返回完整角度、速度、扭矩、使能、故障及 CAN 状态。

低速诊断还打印 `cmd_v`（板端实际计算的输出轴速度参考）、`ref`（位置参考角度）、
`gap_max`（本次运动中控制更新的最大间隔）、`late`（启动以来控制调度落后次数）、
`tx_busy`（启动以来 CAN 发送繁忙次数）。若实际速度忽停忽快，而 `cmd_v` 连续、`ref` 匀速推进，
应继续核对电机低速响应与实际负载；若控制间隔或发送异常，应先处理控制/通信时序。
该诊断只读取控制状态，不更改速度算法、倍率或 MIT 增益。

## 设置阈值后机械寻零

协议仍为：

```text
HAT<阈值T>V<速度>D<最大搜索角度>M<中止扭矩>Z
```

| 参数 | 含义 |
| --- | --- |
| A | 固定为 1 号电机 |
| T | 起步完成且实际走满 5° 后才使用的触零判定阈值，取电机侧扭矩绝对值，0.05 Nm 起，须小于 M |
| V | 负向搜索的输出轴速度幅值，0.005～0.3 rad/s |
| D | 从启动位置起算的最大负向搜索行程，须大于 5°，最多 90° |
| M | 从收指令到结束一直有效的反馈中止阈值，大于 T、不超过 50 Nm |
| Z | 结束符 |

以下仅为指令格式示例。3:1 配置的阈值按装好减速机构后的实测扭矩选择：

```text
HAT0.90V0.30D15M1.20Z
```

D15 允许从本次起点向负方向走最多 15°。按起点到挡块的实际距离选 D。当前台架测试从离挡块至少 10° 的空行程起步。

1. `STARTUP` 在 250 ms 内把负向速度参考从 0 升至 −V。缓升结束后，需收到实际向负方向移动至少 0.25°、负向反馈速度达到设定值 75% 的新反馈来确认起步。
2. `APPROACH` 以 −V 继续向负方向走。实际相对起点走满 5° 后进入 `SEEK`。
3. `SEEK` 继续以 −V 搜索。实际位置仍在起点 5° 之外且新反馈满足 `abs(torque) > T` 时，记录该帧角度和扭矩，切换到中性输出并进入 `DONE`。扭矩达到 M、反馈异常或收到 `SZ` 时优先中止。

触发后发送中性输出。电机仍使能，主动保位停止。固件在 5 ms 控制周期内更新输出，机构可能因惯性继续滑动。

正常状态输出：

```text
OK HOME A START
HOME A STARTUP | reason=NONE
HOME A APPROACH | reason=NONE
HOME A SEEK | reason=NONE
HOME A DONE | reason=NONE | contact=-1.00 deg | contact_torque_motor=-0.916 Nm
OK HOME A DONE ZERO_UNCHANGED
```

`contact` 和 `contact_torque_motor` 分别是首次超过 T 时的实际角度和电机侧扭矩。

DONE 为本次动作的终态；完成后没有持续保持或继续检查这次找零的反馈，
之后电机断电或掉反馈不会把已完成结果改成 FAILED。QZ 仍如实显示当前 NO_DATA / STALE / 故障。
找零过程沿用原坐标。若要把停稳后的位置保存为驱动器零位，等 `HOME A DONE` 且电机静止至少 250 ms，再发送 `ZEROA`，成功时返回 `OK ZERO A FLASH`。写入期间保持电机供电稳定。`OAZ` 设置的是 MCU RAM 软件零点。单电机标定固件支持 `ZEROA`，六电机固件支持 `ZEROA` ～ `ZEROF`。

## 行程和异常保护

搜索可从软件限位及两侧 5° 余量内启动。启动后可以越过软件 0°，下限为“启动位置 − D”。位置参考最多领先实际位置 2°，搜索范围受 CAN 位置映射约束。
2 秒内无法确认起步则中止。确认起步后等待走满 5° 的限时为 0.0872665 / V + 2 秒。搜索总时长最多 120 秒。
这些边界只用于自动流程；普通位置/速度仍遵守原软件限位。

| 返回 | 含义 |
| --- | --- |
| `ERR HOME CONFIG` | T/V/D/M 不在允许范围；附带实际收到的参数 |
| `ERR HOME OVER_TORQUE` | 扭矩达到 M，立即中止输出；起步前及整个寻零过程有效 |
| `ERR HOME FEEDBACK` / `ERR FEEDBACK` | 动作中反馈超过 50 ms、缺失、失能或故障 |
| `ERR HOME TRAVEL` | 搜索到边界或实际位置越界 |
| `ERR HOME TIMEOUT` | 起步或搜索超时，附带阶段、速度及当前扭矩 |
| `ERR HOME RANGE` | 搜索范围超出 CAN 位置映射 |
| `ERR HOME BUSY` | 自动流程中又收到运动/找零/设零指令；原流程继续 |

动作中 `SZ`、USB 会话中断或反馈异常会撤掉输出。恢复连接不会自动续跑。
中性输出不能提供主动保位。M 是反馈中止阈值，不是驱动器硬件限扭参数。

## 减速比和反馈单位

标定倍率 `MOTOR1_CALIBRATION_GEAR_RATIO` 默认为 3。固件发送位置和速度时乘以 3，解码反馈位置和速度时除以 3。
`torque_motor` 和 `peak_abs` 保留电机侧数值，设置 T/M 时直接使用这个单位。拆下减速机构进行直驱测试时，将标定倍率改为 1 后重新编译并烧录。

## 电脑工具与验证

CuteCom 使用 Plain 文本发送，内部不加空格。也可先关闭占用端口的串口助手后使用：

```bash
# 先确认标定模式，在足够空行程处试跑 1 秒，结束发送 SZ
python3 -B /home/acheng/STM32Code/DogH7/tools/motor1_control.py --device /dev/ttyACM0 --command VA-0.3Z --seconds 1

# 只查询和观测，不发送运动命令
python3 -B /home/acheng/STM32Code/DogH7/tools/motor1_torque.py --device /dev/ttyACM0 --seconds 10
```

自动 HAT 命令的电脑工具等待 DONE 后退出，默认最多等待 150 秒；可用 `--seconds` 指定等待时间。
异常、超时或 Ctrl+C 尝试发送 SZ。
`python3 -B tests/run_host_tests.py` 验证缓升起步、按新反馈开始判定触零、触零时立即输出中性帧、完成后结果保持、
匀速搜索的 VA 帧一致性、直驱与 3:1 换算、七个中性槽、扭矩打印及 CAN 峰值统计、超扭矩、
反馈、行程、超时和 tick 回绕。主机测试不启动实机运动；实测阈值需用台架反馈确定。
