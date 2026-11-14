# USB 控制三电机

`Debug` / `Release` 使用原生 USB FS CDC 接收命令，通过现有 CAN FD 广播帧控制
A、B、C 三台电机。W5500 和 UDP 仍然移除。`Echo` 保留 USB 原样回显。

## 接线、CubeMX 和烧录

- USB：开发板 Type-C（PA11 D− / PA12 D+）接电脑，选择 `/dev/ttyACM*`。
- 电机：继续使用原来的 CAN FD 接线、电机电源和 CAN ID，A=1，B=2，C=3。
- USART1 已移除，PA9 / PA10 已释放，不再初始化串口或启用串口中断。
- CubeMX 的 `DogH7.ioc` 已同步为 USB 通信：使用 USB_OTG_FS Device CDC、PLL3Q 48 MHz 和原有 CAN FD。
  USB 的休眠时钟修复保留。应用修改位于生成文件的 USER CODE 区域，新模块通过顶层 CMake 加入。
  在 CubeMX 中保留 Keep User Code；重新生成后用现有 CMake 编译。

```bash
./scripts/build.sh Debug
./scripts/flash.sh Debug
```

VS Code 按 F5 选择 `Debug with OpenOCD` 或 `USB Motor control with OpenOCD`，
均编译、烧录并自动运行 `build/Debug/DogH7.elf`。
`USB Echo with OpenOCD` 仍运行 Echo，只回显，不控制电机。
代码提示默认使用 Debug 编译数据库。

固件先配置三台电机 MIT 模式并使能。首条有效运动命令之前，CAN 广播使用零刚度槽位，
不会自动执行原先的零度位置轨迹。正常运动需要三台电机均有 50 ms 内的反馈且无故障。
电机初始化未完成时，运动指令返回 `ERR NOT_READY`，应等待电机供电、CAN 通信正常后重发。
启动完成会清理初始化期间的输入，避免执行排队的旧运动指令。

## 第三台电机配置

C 暂按与 B 相同型号配置：CAN ID=3、外接减速比=1、方向系数=-1，
输出轴位置限位 0～45°、速度限幅 ±3 rad/s。A/B 的原参数保留。
C 的方向、减速比和通信映射尚未通过实机确认；按实际安装修改
`Core/Src/main.c` 的 `MOTOR3_ID`、`MOTOR3_GEAR_RATIO`、`MOTOR3_DIRECTION`、
`motor3_range` 后重新编译。三个 Motor ID 必须不同并位于 1～8。

三台连接同一条 CAN FD 总线（仲裁段 1 Mbps、数据段 5 Mbps），
电机需配置为 CAN FD 协议，并令 CAN_MASTER=-1，使反馈 ID 分别为 1、2、3。
固件不会自动修改或保存电机节点 ID、CAN_MASTER、机械零位或通信映射参数。

按手册 6.2.1，5 ms 周期仍只发送一帧 ID=0x20、DLC=64 的广播帧：
A 使用 Byte0～7，B 使用 Byte8～15，C 使用 Byte16～23，其余槽位保持零刚度 MIT 编码。
初始化时三台的 MIT 模式全部确认后才进入使能阶段；第三台未接好时不能执行运动命令。

## 命令

使用 ASCII 文本，英文大写，`E` 结束一条命令，可以附加 CR/LF；不要在命令内部加空格。
支持小数和正负号，不接受科学计数法、NaN 或 infinity。
位置和速度指令必须按 A、B、C 顺序提供全部三个数值；旧的 `LA10B20E`、
`VA0.3B0.3E` 缺少 C，返回 `ERR FORMAT`，不会默认让 C 回零。
USB 是字节流，允许拆包和多条命令连续发送，例如 `LA10B20C20EQE`。

| 指令 | 含义 |
| --- | --- |
| `LA10B20C20E` | A 输出轴到 10°，B 到 20°，C 到 20°，位置模式 |
| `VA0.3B0.3C0.3E` | 单次发送后，三台输出轴以 +0.3 rad/s 持续运动到 45° |
| `VA-0.3B-0.3C-0.3E` | 单次发送后，三台输出轴以 −0.3 rad/s 持续运动到 0° |
| `SE` | 取消三台电机的轨迹，保持当前位置；保持使能，并非失能指令 |
| `QE` | 立即读取三台电机的完整反馈，不修改运动目标 |

位置范围 A/B/C 都是 **0～45°**。输出轴速度范围 A 为 **−1～+1 rad/s**，
B/C 为 **−3～+3 rad/s**。越界指令整条拒绝，不会只更新其中一台电机。

A/B 输出轴以用户观察的顺时针为正方向，C 暂沿用 B 的方向系数（需核对实际安装）：`VA0.3B0.3C0.3E` 顺时针转、角度增加，
`VA-0.3B-0.3C-0.3E` 逆时针转、角度减小。
A 保留外接 3 倍减速，`输出轴角度 = 电机角度 / 3`；B/C 为 `输出轴角度 = −电机角度`。
例如命令 A=30°、B=30°、C=30° 时，电机侧分别为 +90°、−30°、−30°。
全部输入和输出都使用外部输出轴坐标，电脑端无需重复换算。
零位仍是原来的机械零位，没有新增偏移。A/B 原方向保留；C 的软件正方向需与实际安装核对。

## 反馈和异常

正常时每 20 ms（50 Hz）输出一组，三台电机各一行，使用 ASCII 标签、明确单位和 CR/LF 换行。
USB 参数及 CAN 的 5 ms 控制周期保持原值。以下仅为格式示例，并非实机测量记录：

```text
[12340 ms] A(id=1) angle=+30.00 deg | speed=+0.300 rad/s | torque_motor=+1.250 Nm | temp=25 C | enabled=ON | status=0x0001 | faults=NONE | age=0 ms
[12340 ms] B(id=2) angle=+15.00 deg | speed=+0.300 rad/s | torque_motor=-0.500 Nm | temp=26 C | enabled=ON | status=0x0001 | faults=NONE | age=0 ms
[12340 ms] C(id=3) angle=+20.00 deg | speed=+0.300 rad/s | torque_motor=-0.500 Nm | temp=26 C | enabled=ON | status=0x0001 | faults=NONE | age=0 ms
```

| 字段 | 含义 |
| --- | --- |
| `[12340 ms]` | MCU 启动以来的毫秒时间；同一组 A/B/C 使用相同时间戳 |
| `A(id=1)` / `B(id=2)` / `C(id=3)` | 电机名称和 CAN 节点 ID |
| `angle` | 外部输出轴实际角度，单位度，保留 2 位小数；A 已除以 3，A/B 以顺时针为正，C 暂用 B 的方向配置 |
| `speed` | 外部输出轴实际角速度，rad/s，保留 3 位小数；使用相同方向及减速换算 |
| `torque_motor` | 电机反馈的电机侧扭矩，Nm，保留 3 位小数；保留电机侧符号，没有乘外接减速比或换算输出轴方向 |
| `temp` | 线圈温度，摄氏度，原始温度字节减 40 |
| `enabled` | 反馈状态 Bit0：ON=使能，OFF=失能 |
| `status` | 完整 16 位反馈状态字，以十六进制显示，包含未解释的位 |
| `faults` | 已定义故障位的名称；多个以 `|` 分隔，NONE 表示无已定义故障 |
| `age` | MCU 距最近一帧该电机反馈的时间，单位 ms；这不是 USB 通信延迟 |

`QE` 及有效控制命令会立即触发一组完整反馈。反馈均来自电机 CAN 回包，不能当作目标已到达的确认。
没有收到过该电机回包时显示 `NO_DATA`；回包超过 50 ms 未更新时显示 `STALE` 及过期时间，
此时不输出旧的角度、速度等数值，避免误判为实时反馈：

```text
[12340 ms] A(id=1) NO_DATA
[12340 ms] B(id=2) STALE | age=120 ms
[12340 ms] C(id=3) NO_DATA
```

已解码的 8 字节电机反馈布局：

| 字节 | 内容 |
| --- | --- |
| Byte0～1 | 16 位位置，高字节在前；映射 −12.5～+12.5 rad，再换算输出轴 |
| Byte2 和 Byte3 高 4 位 | 12 位速度；映射 −10～+10 rad/s，再换算输出轴 |
| Byte3 低 4 位和 Byte4 | 12 位电机侧扭矩；映射 −50～+50 Nm |
| Byte5 | 温度原始字节，减 40 得摄氏度 |
| Byte6～7 | 16 位状态，高字节在前 |

映射范围必须与电机保存的 CAN 参数一致。反馈角度不会按控制限位裁剪，超出 0～45° 的实际反馈也会显示，
以便发现异常；控制目标仍受原限位保护。该反馈格式没有电流字段，不从扭矩虚构电流值。

| 故障位 / 名称 | 含义 |
| --- | --- |
| Bit1 `BUS_OVERVOLT` | 母线过压 |
| Bit2 `PHASE_OVERCURRENT` | 相电流过流 |
| Bit3 `WINDING_OVERTEMP` | 线圈过温 |
| Bit4 `OVERSPEED` | 超速 |
| Bit8 `STALL` | 堵转 |
| Bit10 `DRIVER_OVERTEMP` | 驱动板过温 |
| Bit11 `BUS_UNDERVOLT` | 母线欠压 |
| Bit12 `POS_LIMIT` | 电机位置超限故障 |
| Bit13 `CAN_TIMEOUT` | 电机 CAN 通信超时故障 |

例如 `status=0x2003` 表示使能、母线过压及 CAN 超时，显示 `faults=BUS_OVERVOLT|CAN_TIMEOUT`。
这里的电机 `POS_LIMIT` 故障位与下位机正常执行 0～45° 软件限位是两个概念。

| 异常反馈 | 含义 |
| --- | --- |
| `ERR FORMAT` | 命令不完整、字符非法或长度超出 63 字节（不含 E） |
| `ERR FRAME_TIMEOUT` | 半条命令超过 100 ms 未继续发送，已丢弃 |
| `ERR RANGE` | 角度或速度越界，三台目标均未更新 |
| `ERR NOT_READY` | 电机初始化未完成 |
| `ERR FEEDBACK` | 任一电机缺少近期反馈或反馈带故障，拒绝新运动；运动中出现则停止轨迹 |

**速度命令单次发送即可**。`VA1.0B1.0C1.0E` 会保持输出轴 +1 rad/s 目标，
由下位机每 5 ms 持续更新 CAN 控制帧，直到 45°；`VA-1.0B-1.0C-1.0E` 运动到 0°。
到边界后位置目标钳位、向外速度参考归零，继续保持边界目标；反向命令可离开边界。
新指令可以随时更新速度或切换为位置模式，`SE` 可在中途停止。
USB 的重发频率不决定 CAN 控制周期，不需要通过重复发送来维持运动。
位置命令同样发送一次即可，按原来的 5 ms CAN 控制周期和速度斜坡移动到目标并保持。

旧版 USB 控制加了 500 ms 速度指令超时，单次 +1 rad/s 从 0° 出发约在
`1 × 0.5 × 180/π = 28.65°` 停下，并输出 `ERR VELOCITY_TIMEOUT`。
这与单次指令持续到限位的用法不符，现已移除；限位仍为 0～45°，USB 收发与 CAN 周期保持原值。

`SE` 或 USB 栈检测到挂起/重新配置时，优先以近期反馈角度保持；
若反馈已过期，则保持最后生成的指令角度。停止轨迹不等于立即消除机械惯性或电机失能。
连接恢复后不会续跑旧指令，需要重新发送。关闭电脑串口窗口不一定触发 USB 取消配置，
所以关窗口本身不是停止命令；需要中途停止时先发送 `SE`，否则速度模式会继续执行到限位。

接收队列 1 KiB，空间不足通过 USB NAK 暂停 OUT；发送队列 2 KiB，
主机不读或队列满时整组 A/B/C 反馈丢弃，电机控制不等待 USB。USB 中断只负责搬运字节，
主循环每次最多解析 256 字节。`usb_motor_diagnostics` 可在调试器查看收发、流控及丢反馈计数。
USB 重新配置会清理旧收发队列和半条命令。

## 电脑端测试

先关闭占用同一端口的串口助手。脚本仅依赖 Python 标准库，默认查询，不会默认发送运动命令：

```bash
# 查询并显示 2 秒完整反馈
python3 -B tools/usb_motor.py --device /dev/ttyACM0

# 移动到较小角度并显示反馈，程序退出后仍保持位置目标
python3 -B tools/usb_motor.py --device /dev/ttyACM0 --command LA5B5C5E --seconds 3

# 单次发送速度指令，接收 3 秒后脚本主动发送 SE（板端命令本身无 3 秒超时）
python3 -B tools/usb_motor.py --device /dev/ttyACM0 --command VA0.3B0.3C0.3E --seconds 3

# 停止并保持
python3 -B tools/usb_motor.py --device /dev/ttyACM0 --command SE
```

只有一个 `/dev/ttyACM*` 时可省略 `--device`。速度测试正常退出或按 Ctrl+C 时会尝试发送 `SE`；
脚本的 `--seconds` 是电脑端测试持续时间，正常到时主动发送 `SE`，可能早于到达限位。
可选 `--rate 20` 循环更新速度，但板端不要求重发。
进程被强制终止且 USB 仍保持连接时，板端会继续最后的速度命令到限位。
USB 挂起/重配置、反馈过期或电机故障仍会停止轨迹。收到 ERR 时脚本会显示原因并退出。

也可以使用 CuteCom：选原生 USB CDC 设备，关闭本地回显，发送上述文本；
USB 的 115200 设置只用于 CDC line coding，不限制 USB FS 线路速率。
直接单次发送速度命令即可运动到限位，不必开启循环发送。

## 验证范围

主机自动测试通过真实 CDC 回调、收发队列及从 `main.c` 提取的实际控制函数，
覆盖拆包/粘包、三电机原子限幅、已知 CAN 帧的全部字段解包、正负值与极值格式化、
多故障位显示、反馈过期与缺失、停止、单次速度指令正反向到限位、
半帧超时、重配置、RX 满时 NAK、TX 缓冲生命周期与忙重试。
增加了第三个广播槽位、三台初始化顺序、C 的 CAN 超时恢复、C 单独反馈异常、
三行故障反馈完整性及队列满时整组丢弃的测试。
运行 `python3 -B tests/run_host_tests.py` 可复现；Debug / Release / Echo 均需编译通过。
这些是无硬件测试，不能替代电机实机验证，也不代表新的通信延迟测量。
