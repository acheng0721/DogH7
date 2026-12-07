# USB 控制 12 电机（双路 CAN FD）

`Debug` / `Release` 使用原生 USB FS CDC 接收命令，通过 **FDCAN1（前腿 `A～F`）** 与 **FDCAN2（后腿 `a～f`）** 两条独立 CAN FD 总线广播控制 12 台电机。
后腿 `a～c`（左后腿 7～9）、`d～f`（右后腿 10～12）分别沿用左前腿 `A～C`（1～3）、右前腿 `D～F`（4～6）的减速比、方向系数、限位、通信映射和 MIT 增益。
`Echo` 仍为 USB 原样回显固件，不解析电机指令。

## 接线、配置和烧录

- USB：开发板 Type-C（PA11 D− / PA12 D+）接电脑，选择 `/dev/ttyACM*`。
- **FDCAN1（PD0 RX / PD1 TX）**：连接前腿 6 台电机（`A～C` 左前腿、`D～F` 右前腿），总线上 CAN 节点 ID 设为 `1～6`，仲裁段 1 Mbps、数据段 5 Mbps。
- **FDCAN2（PB12 RX / PB13 TX）**：连接后腿 6 台电机（`a～c` 左后腿、`d～f` 右后腿），总线上 CAN 节点 ID **同样设为 `1～6`**（走 `0x20` 64 字节广播帧），仲裁段 1 Mbps、数据段 5 Mbps；向 USB 上报反馈时自动映射为 `id=7～12`。
- 所有电机均使用 CAN FD 协议，`CAN_MASTER=-1`，使反馈 ID 为各自总线内的节点 ID（1～6）。
- 电机零位可用上位机指令 `ZEROA` ～ `ZEROF`、`ZEROa` ～ `ZEROf` 手动设置。
- `DogH7.ioc` 已配置 `FDCAN1`（`MessageRAMOffset=0`）、`FDCAN2`（`PB12/PB13`，`MessageRAMOffset=1280`）以及 USB_OTG_FS Device CDC。CubeMX 重新生成时保留 Keep User Code，再使用现有 CMake 编译。

在当前工程 `/home/acheng/STM32Code/DogH7` 中执行：

```bash
./scripts/build.sh Debug
./scripts/flash.sh Debug
```

VS Code 的 `Debug with OpenOCD` 和 `USB Motor control with OpenOCD` 使用 Debug 电机固件；
`USB Echo with OpenOCD` 使用 Echo 固件。

固件先确认六台的 MIT 模式，再进入六台使能阶段。首条有效运动命令前，广播使用零刚度槽位，
不会自动回零。初始化未完成时运动指令返回 `ERR NOT_READY`。
启动完成会清理初始化期间的输入，避免执行排队的旧运动指令。
运动要求六台都有 50 ms 内的反馈且无故障；任一台缺失、反馈过期或故障会拒绝新运动并停止全部已有轨迹。

## 电机参数与 CAN 广播

| 电机 / CAN ID | URDF 对齐位置范围 | 机械零位对应角 | 外接减速比 | 方向系数 | 输出轴速度上限 |
| --- | --- | --- | --- | --- | --- |
| A / 1、a / 7（左膝） | −30～60° | +60° | 3 | +1 | ±1 rad/s |
| D / 4、d / 10（右膝） | −30～60° | +60° | 3 | −1 | ±1 rad/s |
| B / 2、b / 8（左大腿） | −90～0° | 0° | 1 | −1 | ±3 rad/s |
| E / 5、e / 11（右大腿） | −90～0° | 0° | 1 | +1 | ±3 rad/s |
| C / 3（左前侧摆）、f / 12（右后侧摆） | −90～90° | 0° | 1 | +1 | ±3 rad/s |
| F / 6（右前侧摆）、c / 9（左后侧摆） | −90～90° | 0° | 1 | −1 | ±3 rad/s |

代码在 `Core/Src/main.c`，全部 12 轴角度与 `robot.urdf` 原生关节角（度）直接 1:1 对齐：

- A/a（左膝）：`URDF角度 = 电机角度 ÷ 3 + 60°`；贴紧大腿机械限位标零（`ZEROA/a`）后报 `+60°`，向外展开减小至 `0°`、`-30°`。
- D/d（右膝）：`URDF角度 = −电机角度 ÷ 3 + 60°`；贴紧大腿机械限位标零（`ZEROD/d`）后报 `+60°`，向外展开减小。
- B/b（左大腿）：`URDF角度 = −电机角度`；竖直朝下 `0°`，向后摆为负（`-90～0°`）。
- E/e（右大腿）：`URDF角度 = 电机角度`；竖直朝下 `0°`，向后摆为负（`-90～0°`）。
- C/f（左前/右后侧摆）：`URDF角度 = 电机角度`；F/c（右前/左后侧摆）：`URDF角度 = −电机角度`；四腿均为外撇（外八）为正、内收为负。
- 输出轴速度使用相同方向和减速换算；扭矩反馈保留电机侧数值（过载保护：`A/D/a/d > 6 Nm`、其余 `> 18 Nm` 立即停机，输出轴统一 `18 Nm`）。

例如六轴为 `+30°, −30°, +20°, +30°, −30°, +20°` 时，电机侧目标依次为 `−90°、+30°、+20°、+90°、−30°、−20°`。
零位沿用电机保存的机械零位，无额外偏移；方向需与实际安装对应。

每 5 ms 仍只发送一帧 ID=0x20、DLC=64 的广播帧：

| 电机 | 字节 |
| --- | --- |
| A / 1 | 0～7 |
| B / 2 | 8～15 |
| C / 3 | 16～23 |
| D / 4 | 24～31 |
| E / 5 | 32～39 |
| F / 6 | 40～47 |
| 未使用槽位 7、8 | 48～63，零刚度 MIT 编码 |

## 命令

使用 ASCII 文本，按 `A B C D E F a b c d e f` 顺序填写 12 轴，**Z 结束一条指令**，可在末尾追加 CR/LF，内部不加空格。
E 是 5 号电机标识，不再结束指令。旧三电机/六电机协议、E 结尾、SE/QE 均不再接受。
数字支持小数和正负号，不接受科学计数法、NaN 或 infinity；串口助手使用 Plain 文本模式。
最多 511 字节正文加一个 Z，总长 512 字节。

### 1. MIT 纯 PD 角度控制（无速度字段）

```text
AL30BL30CL30DL30EL30FL30aL30bL30cL30dL30eL30fL30Z
```

直接下发 12 轴目标角度（速度前馈为 0），采用按外接减速比折算的 MIT `Kp`/`Kd` 直接跟踪目标角度。

### 2. 指定速度到目标位置（带 `V<速度>` 字段）

按 `A～F`、`a～f` 顺序，每路填写 `<轴>L<角度>V<速度>`：

```text
AL30V0.3BL30V0.3CL30V0.3DL30V0.3EL30V0.3FL30V0.3aL30V0.3bL30V0.3cL30V0.3dL30V0.3eL30V0.3fL30V0.3Z
```

上述命令使 12 轴各以 `0.3 rad/s` 匀速推进到 `30°`，到位后速度前馈归零并保持。角度单位为输出轴度数，速度为输出轴正幅值 rad/s：`A/D/a/d` 为 `0 < v ≤ 1`，`B/C/E/F/b/c/e/f` 为 `0 < v ≤ 3`。单条位置指令中所有 12 轴必须统一带 `V` 或统一不带 `V`，不可混用。
运动方向由参考位置与目标决定；回零或去负角度时速度仍填写正数。
零速度、负速度或任何越界参数整条拒绝。

```text
AL0BL0CL0DL0EL0FL0aL0bL0cL0dL0eL0fL0Z
AL0V0.3BL0V0.3CL0V0.3DL0V0.3EL0V0.3FL0V0.3aL0V0.3bL0V0.3cL0V0.3dL0V0.3eL0V0.3fL0V0.3Z
```

每 5 ms 按指定速度匀速推进位置参考，不使用 T 型加减速规划；最后一步对齐目标，
到位后速度前馈归零并保持。0° 到 30° 在 0.3 rad/s 下约需 1.75 s，在 1 rad/s 下约需 0.525 s；
实际跟随取决于负载和增益。相同目标重复发送不会重新从反馈位置起步，运行中可立即修改目标和速度或反向。
底层仍为 MIT：位置、速度前馈、Kp=30、Kd=2、前馈扭矩=0，封包时换算方向和减速比。

六轴必须完整提供，收到 Z 且全部校验通过后才一起更新。
若只想让 A 从 0° 到 30°，其他五轴保持 0°，可发：

```text
AL30V0.3BL0V0.3CL0V0.3DL0V0.3EL0V0.3FL0V0.3Z
```

其他轴填写的是要保持的目标角度；若它们当前不在 0°，上例会让它们回到 0°。

### 速度、停止和查询

| 指令 | 含义 |
| --- | --- |
| `VA0.3B0.3C0.3D0.3E0.3F0.3a0.3b0.3c0.3d0.3e0.3f0.3Z` | 12 轴以 +0.3 rad/s 持续运动到各自上限 |
| `VA-0.3B-0.3C-0.3D-0.3E-0.3F-0.3a-0.3b-0.3c-0.3d-0.3e-0.3f-0.3Z` | 12 轴以 −0.3 rad/s 持续运动到各自下限 |
| `VA0B0C0D0E0F0a0b0c0d0e0f0Z` | 12 轴速度参考归零 |
| `SZ` | 取消全部轨迹并保持位置，保持使能 |
| `QZ` | 立即查询 12 台完整反馈（`A(id=1)`～`f(id=12)`），不修改目标 |

速度模式的速度有正负号，必须带齐六轴，可用 0 保持某轴。
单次发送即可，不需要循环发送；下位机每 5 ms 继续更新 CAN 帧，直到限位、停止指令或反馈/USB 会话异常。
到边界时位置参考钳位、向外速度归零，反向指令可离开边界。
USB 重发频率不决定 CAN 周期，当前没有旧版的 500 ms 速度指令超时。

软件限位只约束控制参考，实际机械过冲取决于跟踪状态。
`SZ` 优先以近期反馈角度保持；反馈过期时保持最后生成的参考角度，C/F 负角度不会被改为 0°。
任一轴的实际反馈角度偏离原限位超过 5° 时，整条位置或速度指令都会被拒绝。正在运行的普通轨迹也会停止，越界轴撤掉主动保位。回到 5° 余量内后需重发运动指令。端点比较预留一个 CAN 位置量化步长。
在余量内，可从实际位置按指令速度返回原范围。向外的速度指令停止推进，位置指令的目标仍须在原范围内。`SZ` 在余量内保持实际位置，`QZ` 继续返回实际角度。
USB 栈检测到挂起/重新配置时会取消轨迹，恢复后需重发。
关闭串口窗口不一定触发 USB 重新配置，需要中途停止时先发送 `SZ`。

USB 为字节流，支持拆包、跨 64 字节 USB 包及连续多帧，例如 `QZQZ`。
仅收到 A～E 或半条指令不会先更新部分电机；半帧超过 100 ms 未继续输入时会被丢弃。

### 手动保存单台电机的零位

先发 `SZ` 停止运动，等待电机静止至少 250 ms，再单独发送 `ZEROA`～`ZEROF`（FDCAN1 ID 1～6）或 `ZEROa`～`ZEROf`（FDCAN2 ID 1～6，上报 `id=7～12`）。串口可直接发送这 5 个字符，也可以加换行。批量发送时请等上一条完成再发下一条。

固件给选中的电机发送一次标准 CAN FD 帧，报文 ID 为 `0x100 + Motor ID`，数据为 `FF FF FF FF FF FF FF FE`。目标电机收到后把当前位置设为零位并写入自身 Flash。按手册要求，发送后至少 1 秒保持电机供电稳定。目标轴从设零开始暂停主动保位，下一条有效运动指令会重新建立该轴的控制参考。

固件等待写入时间并收到该轴接近 0° 的新反馈后，返回 `OK ZERO A FLASH`（字母随目标变化）。`ERR ZERO_MOVING` 表示运动尚未停止或反馈尚未稳定，`ERR ZERO_BUSY` 表示已有设零操作进行中，`ERR ZERO_TX` 表示 CAN 发送未确认，`ERR ZERO_VERIFY` 表示未读到可确认的新零位。后两种情况下可先用 `QZ` 查看当前角度。

## 反馈和异常

正常每 20 ms 输出一组六行反馈，A～F 使用相同时间戳。`QZ` 和有效控制命令也会触发一组反馈。
以下仅为格式示例：

```text
[12340 ms] A(id=1) angle=+30.00 deg | speed=+0.300 rad/s | torque_motor=+1.250 Nm | temp=25 C | enabled=ON | status=0x0001 | faults=NONE | age=0 ms
[12340 ms] B(id=2) angle=+30.00 deg | speed=+0.300 rad/s | torque_motor=-0.500 Nm | temp=26 C | enabled=ON | status=0x0001 | faults=NONE | age=0 ms
[12340 ms] C(id=3) angle=+30.00 deg | speed=+0.300 rad/s | torque_motor=-0.500 Nm | temp=26 C | enabled=ON | status=0x0001 | faults=NONE | age=0 ms
[12340 ms] D(id=4) angle=+30.00 deg | speed=+0.300 rad/s | torque_motor=+1.250 Nm | temp=25 C | enabled=ON | status=0x0001 | faults=NONE | age=0 ms
[12340 ms] E(id=5) angle=+30.00 deg | speed=+0.300 rad/s | torque_motor=-0.500 Nm | temp=26 C | enabled=ON | status=0x0001 | faults=NONE | age=0 ms
[12340 ms] F(id=6) angle=+30.00 deg | speed=+0.300 rad/s | torque_motor=-0.500 Nm | temp=26 C | enabled=ON | status=0x0001 | faults=NONE | age=0 ms
```

| 字段 | 含义 |
| --- | --- |
| `[12340 ms]` | MCU 启动后的毫秒时间 |
| `A(id=1)` ～ `F(id=6)` | 电机名称及 CAN ID |
| `angle` | 输出轴实际角度，度，2 位小数 |
| `speed` | 输出轴实际速度，rad/s，3 位小数 |
| `torque_motor` | 电机侧实际扭矩，Nm，3 位小数；保留电机侧符号 |
| `temp` | 线圈温度，摄氏度 |
| `enabled` | 状态 Bit0：ON=使能，OFF=失能 |
| `status` | 完整 16 位状态字，十六进制 |
| `faults` | 已定义故障名称，多个以 `|` 分隔，无故障为 NONE |
| `age` | 距最近该电机 CAN 反馈的时间，ms；不是 USB 延迟 |

反馈来自 CAN 回包，不能作为目标已到达的确认。未收到回包时显示 `NO_DATA`；
超过 50 ms 未更新显示 `STALE | age=120 ms`，不输出过期的角度/速度数值。

已解码的 8 字节电机反馈布局：

| 字节 | 内容 |
| --- | --- |
| Byte0～1 | 16 位位置，高字节在前；映射 −12.5～+12.5 rad，再换算输出轴 |
| Byte2 和 Byte3 高 4 位 | 12 位速度；映射 −10～+10 rad/s，再换算输出轴 |
| Byte3 低 4 位和 Byte4 | 12 位电机侧扭矩；映射 −50～+50 Nm |
| Byte5 | 温度原始字节，减 40 得摄氏度 |
| Byte6～7 | 16 位状态，高字节在前 |

映射范围必须与电机保存的 CAN 参数一致。反馈角度不会按控制限位裁剪，超出各轴软件限位的实际反馈也会显示，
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
这里的电机 `POS_LIMIT` 故障位与下位机正常执行各轴软件限位是两个概念。

| 异常反馈 | 含义 |
| --- | --- |
| `ERR FORMAT` | 指令不完整、非法字符、顺序错误或正文超过 255 字节 |
| `ERR FRAME_TIMEOUT` | 半帧超过 100 ms 未继续发送，已丢弃 |
| `ERR RANGE` | 任一路角度或速度越界，六路均未更新 |
| `ERR POS_LIMIT <轴>` | 该轴的实际位置超出原软件限位超过 5°，拒绝启动运动或停止正在运行的普通轨迹 |
| `ERR NOT_READY` | 电机初始化未完成 |
| `ERR FEEDBACK` | 任一电机反馈缺失、过期或带故障，拒绝新运动；运动中出现则停止全部轨迹 |

RX 队列 1 KiB，空间不足时以 USB NAK 暂停 OUT；TX 队列 4 KiB。
主机不读或发送队列满时整组六行反馈丢弃，控制不等待 USB。
USB 中断只搬运字节，主循环每次最多解析 256 字节；重新配置清理旧队列和半帧。
`usb_motor_diagnostics` 可在调试器查看收发、流控和丢反馈计数。

## 电脑端测试

先关闭占用同一端口的串口助手。脚本仅依赖 Python 标准库，默认发送 QZ 查询：

```bash
python3 -B tools/usb_motor.py --device /dev/ttyACM0

# 指定位置和速度，退出后仍保持目标
python3 -B tools/usb_motor.py --device /dev/ttyACM0 --command AL5V0.3BL5V0.3CL5V0.3DL5V0.3EL5V0.3FL5V0.3Z --seconds 3

# 速度测试 3 秒后，脚本主动发送 SZ
python3 -B tools/usb_motor.py --device /dev/ttyACM0 --command VA0.3B0.3C0.3D0.3E0.3F0.3Z --seconds 3

python3 -B tools/usb_motor.py --device /dev/ttyACM0 --command SZ
```

只有一个 `/dev/ttyACM*` 时可省略 `--device`。速度测试结束或 Ctrl+C 时尝试发送 SZ；
`--seconds` 是电脑端测试持续时间，并非板端超时。可选 `--rate 20` 重发速度命令。
进程强制终止且 USB 会话仍保持连接时，板端会继续最后的速度指令到限位。
脚本收到 ERR 会显示原因并退出。

CuteCom 等串口助手使用 Plain 文本，关闭本地回显。115200 仅为 USB CDC 参数，不限制 USB FS 线路速率。

## 验证范围

```bash
python3 -B tests/run_host_tests.py
./scripts/build.sh Debug
./scripts/build.sh Release
./scripts/build.sh Echo
```

主机测试通过真实 CDC 回调、收发队列和从 main.c 提取的控制函数，覆盖：六台初始化失败与回滚、
六个广播槽位和两个空槽位、4/5/6 与 1/2/3 参数对应及 4、5 号方向反转、反馈解码、各轴正反向及限位、
0.3/1 rad/s 位置参考计时、单轴目标变化、重复目标和反向、拆包/连续帧、E 不提前结束、
完整六轴原子校验、反馈缺失/过期/故障、SZ 保持、USB 会话变化、半帧超时与溢出恢复、
RX 满时 NAK、TX 忙重试和整组六行反馈丢弃，以及电脑工具的伪终端收发。
这些属于无硬件验证，实际方向、接线和跟随效果仍需烧录后实机测试。
