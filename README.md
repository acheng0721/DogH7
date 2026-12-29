# DogH7 — STM32H743 四足机器狗底层运动控制固件

[![CI](https://github.com/acheng0721/DogH7/actions/workflows/ci.yml/badge.svg)](https://github.com/acheng0721/DogH7/actions/workflows/ci.yml)

DogH7 是运行在 **STM32H743ZIT6** 上的四足机器人下位机固件。主控通过 USB CDC 接收 12 轴关节指令，每 5 ms 经两路 FDCAN 发送 MIT 控制帧，并采集电机反馈、维特 IMU 姿态和 VL53L0X 测距数据。

[分支与配套程序](#branches) · [编译与烧录](#build) · [电机映射](#axes) · [上电检查与协议](#check) · [保护与日志](#logs) · [固件架构](#arch)

> [!WARNING]
> 12 轴固件上电后会尝试使能电机。首次烧录、换腿或调整方向后，先可靠支撑机身，让四脚悬空，确保可随时切断电机电源。`SZ` 可能保持关节出力，不能代替硬件断电。

<a id="branches"></a>
## 分支与配套程序

| 分支 | 内容 | 入口 |
|---|---|---|
| `main` | STM32 固件、串口调试工具和宿主机测试 | `./scripts/build.sh Debug` |
| [`host-dog-omni`](https://github.com/acheng0721/DogH7/tree/host-dog-omni) | 全向步态规划、键盘控制和 CSV 日志 | 在上位机目录运行 `./scripts/run_dog_omni.sh --interactive` |

首次获取上位机时，可在下位机仓库根目录执行以下命令。已有 `~/DogH7_6` 的用户直接使用原目录。

```bash
git fetch origin host-dog-omni
git worktree add --track -b host-dog-omni "$HOME/DogH7_6" origin/host-dog-omni
```

启动键盘控制前先完成[上电检查](#check)，并关闭占用同一 USB 串口的调试工具。步速、步幅和抬脚高度由上位机规划。修改下位机的轴方向、关节限位或保护参数后，需重新编译并烧录固件。

<a id="build"></a>
## 编译、测试与烧录

### 1. 安装 Linux 工具链（首次执行）
已在 Ubuntu 22.04 x86_64 验证（CMake ≥ 3.22、Arm GNU Toolchain、Ninja、OpenOCD、GDB）：
```bash
./scripts/setup-linux.sh
./scripts/setup-usb.sh      # 安装 ST-Link / DAP / USB CDC udev 规则后重插设备
```

### 2. 编译固件（4 个 Preset）
```bash
./scripts/build.sh Debug              # 12 轴控制调试版（默认）
./scripts/build.sh Release            # 12 轴控制发布版（-Os）
./scripts/build.sh Echo               # USB CDC 纯回显测试版（不启动电机）
./scripts/build.sh Motor1Calibration  # 1 号单电机扭矩标定/自动寻零版
```
产物输出在 `build/<Preset>/` 下，包含 `DogH7.elf`、`DogH7.hex`、`DogH7.bin`、`DogH7.map`。

### 3. 宿主机单元测试（无需开发板）
测试在 Linux 上运行，通过模拟电机和 USB 设备检查状态机、双路 CAN 帧、关节换算、协议解析和过扭矩保护。

```bash
python3 -B tests/run_host_tests.py
```

### 4. 烧录固件（ST-Link / 无线 DAP-WL-ESP）
- **ST-Link（SWD 1 MHz，`openocd.cfg`）**：
  ```bash
  cmake --build --preset CheckConnection   # 检查 ST-Link 与芯片连接
  ./scripts/flash.sh Debug                 # 编译、烧录、校验并复位运行
  ```
- **DAP-WL-ESP（CMSIS-DAP，支持配对接收器或 Wi-Fi USBIP，`openocd-dap.cfg`）**：
  ```bash
  ./scripts/dap-connect.sh "${DAP_IP:?请先设置 DAP_IP}"        # Wi-Fi USBIP 模式先挂载（接收器模式跳过）
  ./scripts/flash-dap.sh --check           # 检查无线 SWD 连接
  ./scripts/flash-dap.sh Debug             # 编译并烧录（干扰大可加 DAP_SWD_KHZ=500）
  ```
- **VS Code**：`Ctrl+Shift+B` 编译，`F5` 选择 `USB Motor control with OpenOCD` 或 `USB Motor control with DAP-WL-ESP` 下载并运行。

---

<a id="axes"></a>
## 硬件接口与 12 轴映射

| 接口 | 引脚 / 参数 | 用途 |
| :--- | :--- | :--- |
| **FDCAN1** | `PD0 (RX)` / `PD1 (TX)`，1 Mbps 仲裁 / 5 Mbps 数据 | 前腿 6 电机（ID 1～6 → `A～F`），每 5 ms 广播 `0x20` 64B |
| **FDCAN2** | `PB12 (RX)` / `PB13 (TX)`，1 Mbps 仲裁 / 5 Mbps 数据 | 后腿 6 电机（ID 1～6 → `a～f`，对外映射 `id=7～12`） |
| **USB FS CDC** | `PA11` / `PA12`，Linux `/dev/ttyACM*` | 100 Hz 双向控制与 12 轴 + IMU 遥测回传 |
| **USART1** | `PA9 (TX)` / `PA10 (RX)`，115200 8N1 | 维特 IMU 11 字节二进制姿态/角速度/加速度输入 |
| **I2C1** | `PB6 (SCL)` / `PB7 (SDA)` | VL53L0X 激光 ToF 测距 |

全部 12 轴参数集中在 [App/Inc/dog_config.h](App/Inc/dog_config.h) 与 [App/Src/dog_config.c](App/Src/dog_config.c)，坐标系全面对齐 URDF 输出轴角度（单位：度）：

| 关节类型 | 轴标签（FL / FR / RL / RR） | 减速比 | 机械零位 URDF 角 | 软件限位 | MIT PD (`Kp / Kd`) | 电机侧过扭矩软阈值 |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| **膝关节** | `A` / `D` / `a` / `d` | 3:1 | `+65°`（贴紧大腿） | `-25° ~ +65°` | `19.5 / 0.55` | `11.5 Nm`（电机侧） |
| **大腿俯仰** | `B` / `E` / `b` / `e` | 1:1 | `0°`（竖直向下） | `-90° ~ 0°` | `90.0 / 4.00` | `28.0 Nm` |
| **髋侧摆** | `C` / `F` / `c` / `f` | 1:1 | `0°`（腿面竖直） | `-90° ~ +90°` | `90.0 / 4.00` | `18.0 Nm` |

---

### 腿位、轴名与方向

USB 轴名区分大小写。下表括号内依次为 USB 显示编号和方向符号。`+` 表示电机原生角度增加时关节角增加，`−` 表示关节角减小。两路总线各自使用节点 ID 1～6。

| 腿位 | 总线 / 节点 ID | 膝关节 | 大腿俯仰 | 髋侧摆 |
|---|---|---|---|---|
| 左前 FL | FDCAN1 / 1～3 | A (1, +) | B (2, −) | C (3, +) |
| 右前 FR | FDCAN1 / 4～6 | D (4, −) | E (5, +) | F (6, −) |
| 左后 RL | FDCAN2 / 1～3 | a (7, +) | b (8, −) | c (9, −) |
| 右后 RR | FDCAN2 / 4～6 | d (10, −) | e (11, +) | f (12, +) |

以上参数适用于 12 轴 Debug / Release 固件。单电机标定模式有独立的方向和限位。更改固件配置后需重新编译、烧录。

<a id="check"></a>
## 上电检查与 USB 指令

主控初始化两路 FDCAN，逐轴确认 MIT 模式，再清除故障并使能电机。所有轴初始化成功后进入 `IDLE`。如果初始化失败，固件会重启总线并重试。

1. 可靠支撑机身，核对供电、CAN 接线、节点 ID 和关节零位。
2. 通过 USB CDC 发送 ASCII 指令 `QZ`，检查 12 轴状态和 IMU 数据。Linux 下可用仓库中的串口工具执行这一步。
3. 确认各轴反馈未超时、`enabled=ON`、`faults=NONE`，且反馈角度与机械姿态一致，再进行运动测试。

```bash
ls -l /dev/serial/by-id/
PORT=/dev/ttyACM0  # 替换为 STM32 虚拟串口，注意与调试器串口区分
python3 -B tools/usb_motor.py --device "$PORT" --command QZ
```

**重上电后先发 `QZ` 核对角度。** 12 轴固件只在首次进入 `IDLE` 后的 2 秒内检查四膝偏移。四膝同时匹配已记录的站姿并满足静止等条件时，固件在 RAM 中补偿约 136.67°。`QZ` 会显示 `KNEE_BOOT`，补偿仅当次上电有效。

> [!IMPORTANT]
> 全向上位机当前的低站姿（前腿 240 mm、后腿 250 mm）尚未纳入[冷启动补偿表](docs/USB_MOTOR_CONTROL.md#冷启动时核对四膝角度)。如果膝角超出 −25° 至 +65° 或反馈与实际姿态不符，暂停起身并检查零位。不要在站姿下发送 `ZEROA` 等标零指令。

12 轴帧按 `ABCDEFabcdef` 排列，每条指令以 `Z` 结束。角度单位为度，速度单位为 rad/s。下表中的省略号代表省略的轴字段，不能原样发送。

| USB 指令 | 说明 |
| :--- | :--- |
| `AL14.0BL-49.0...fL1.2Z` | 12 轴 MIT 纯 PD 角度控制（`V_ref = 0`） |
| `AL14.0V0.3BL-49.0V0.3...Z` | 12 轴位置 + 指定速度匀速斜坡推进 |
| `VA0.3B0.3...f0.3Z` / `<轴>V<速度>Z` | 12 轴速度控制 / 单轴电机侧原生速度调试 |
| `SZ` | 正常运行时停止轨迹并保持当前位置。保护期间会清除过扭矩锁存，见下文 |
| `QZ` | 立即查询 12 轴完整状态 + IMU 数据 |
| `ZEROA` ～ `ZEROf` | 静止 250 ms 后将对应电机当前位置写入驱动器 Flash 零位 |
| `LZ` / `LD<轴>Z` / `LDZ` / `LCZ` | 分别为会话统计 / 单轴波形 / 全轴波形 / 清空缓存 |

<a id="logs"></a>
## 故障保护与板载日志

| 现象 | 含义与检查顺序 |
|---|---|
| `NO_DATA` | 该轴尚未收到有效反馈。若 12 轴全部出现，先检查公共供电、总线和启动流程。任一节点的 MIT 模式确认失败都可能导致启动重试。 |
| `STALE` | 上次反馈已超过 50 ms。按腿位表核对对应总线、节点和接插件。 |
| `WARN SPEED A` | 左前膝电机转速超过监测阈值。查看 `motor_abs`、`limit` 和板端时间戳 `tick`，对照上位机 CSV 定位动作。 |
| `ERR TORQUE A` | 大写 A 指左前膝。先让机身落稳，检查卡滞、关节零位和受力，保留日志。缓降期间不要立即发送 `SZ`。 |
| 直行时偏航 | 核对四腿方向和左右落脚差异，再对照 IMU 的 yaw、Z 轴角速度与实际旋转方向。板载关节日志不包含历史 IMU 数据。 |

### 速度监测

速度报警按**电机侧转速绝对值**判断。膝关节阈值为 9.0 rad/s，大腿和髋侧摆均为 3.0 rad/s。常规反馈中的 `speed` 为关节侧速度，膝关节经 3:1 外置减速后，关节侧 3.0 rad/s 对应电机侧 9.0 rad/s。持续超速只提示一次，回到阈值内后可再次触发。报警不会强制限速、调整 PD 或触发停机。

### 过扭矩保护

固件按电机侧扭矩绝对值判断过载。普通保护采用 60 ms 去抖，快速保护采用 1.6 倍阈值和 15 ms 去抖。四个膝关节的对应阈值为 **11.5 / 18.4 N·m**。触发后，控制器按下表降低刚度并进入阻尼缓降。缓降满 1 秒后，若连续静止 350 ms，或缓降总时长达到 3 秒，控制器进入 `ESTOP`。

| 保护类型 | 触发轴退刚度时间 | 其余轴退刚度时间 |
|---|---:|---:|
| 普通过载 | 180 ms | 800 ms |
| 快速过载 | 100 ms | 300 ms |

阈值用于保护判断，不代表电机可持续输出的额定扭矩。

### 导出板载日志

板端以 100 Hz 记录最近 500 帧，约 5 秒。会话统计可覆盖更长时间。下一次动作可能替换上一段记录，建议在复位或继续测试前导出。在仓库根目录执行以下命令，沿用上电检查时设置的 `PORT`。

```bash
LOG_DIR="build/logs/$(date +%Y%m%d-%H%M%S)"
mkdir -p "$LOG_DIR"
python3 -B tools/usb_motor.py --device "$PORT" --command LZ   --out "$LOG_DIR/summary.txt"
python3 -B tools/usb_motor.py --device "$PORT" --command LDZ  --out "$LOG_DIR/axes.csv"
python3 -B tools/usb_motor.py --device "$PORT" --command LDAZ --out "$LOG_DIR/knee-A.csv"
```

`LDZ` 导出全部关节的目标角和反馈角。`LDAZ` 额外包含 A 轴误差及电机侧扭矩。读取 CSV 时先检查首行会话编号，第二行是列名。只有确认无需保留数据时才使用 `LCZ`。

<a id="arch"></a>
## 固件架构

代码按职责分为四层，依赖方向为 `App → Middleware → Drivers → BSP`，上层严禁直接包含 `stm32h7xx_hal.h` 或调用 `HAL_*`：

```text
DogH7/
├── App/                      # 应用层（零 HAL 依赖，支持宿主机测试）
│   ├── Inc/ & Src/
│   │   ├── app_main.c        # 顶层入口 App_Init() / App_Loop() 与依赖装配
│   │   ├── dog_fsm.c         # 显式 6 态设备状态机
│   │   ├── dog_controller.c  # 12 轴实时控制循环、故障恢复、驱动器标零、指令分发
│   │   ├── dog_telemetry.c   # 电机/IMU/ToF/动作误差日志遥测回传
│   │   └── dog_config.c      # 12 轴参数、限位、PD 增益、过扭矩保护参数表
├── Middleware/               # 中间件层（零 HAL 依赖）
│   ├── Inc/ & Src/
│   │   ├── motor_command.c   # USB ASCII 协议流式解析器
│   │   ├── safety_monitor.c  # 软限位保护 + 过扭矩去抖与零跳变三次 S 曲线缓降算法
│   │   ├── motion_log.c      # 12 轴 100 Hz 动作跟踪误差环形日志与统计
│   │   ├── motor_homing.c    # 单电机扭矩触发自动寻零状态机
│   │   ├── wt_imu_protocol.c # 维特 IMU 11 字节二进制帧解析
│   │   ├── log.c             # 分级日志系统（LOG_E/W/I/D，可插拔 RTT/串口 sink）
│   │   ├── soft_timer.h      # 防溢出的软件周期/超时定时器
│   │   └── telemetry_fmt.c   # 固定小数与故障位掩码格式化
├── Drivers/Devices/          # 设备驱动抽象层（零 HAL 依赖，基于 ops 函数指针表）
│   ├── Inc/ & Src/
│   │   ├── motor_driver.h    # 统一电机抽象接口 MotorDriverOps
│   │   ├── motor_motorevo.c  # Motorevo CAN FD 协议编解码与驱动实现
│   │   ├── motor_mock.c      # 宿主机仿真 Mock 电机驱动（零改动测试 App/）
│   │   ├── imu_driver.h      # 统一 IMU 接口 ImuOps + imu_wt.c
│   │   └── tof_driver.h      # 统一 ToF 接口 TofOps + tof_vl53l0x.c + vl53l0x.c
├── BSP/                      # 板级硬件抽象层（唯一调用 HAL 的用户层）
│   └── Inc/ & Src/           # bsp_fdcan / bsp_uart / bsp_i2c / bsp_flash / bsp_usb / bsp_system
├── Core/                     # STM32CubeMX 外设初始化（初始化与主循环入口）
├── tests/                    # 宿主机 C（ASan+UBSan）与 Python 全量单元测试
├── tools/                    # USB 协议调试与板载日志导出工具
├── scripts/                  # Linux 工具链安装、编译、ST-Link / DAP 烧录脚本
└── docs/                     # 通信协议、标定说明与历史链路压测归档（docs/measurements/）
```

### 设备状态机

```mermaid
stateDiagram-v2
    [*] --> INIT
    INIT --> IDLE : 所有电机进入 MIT 并使能成功
    IDLE --> RUNNING : 收到合法运动指令 (L / V / 单轴V / Homing)
    IDLE --> STANDING : 软件置零 OAZ (标定模式)
    RUNNING --> STANDING : 收到 SZ / 反馈超时 / 角度越界
    STANDING --> RUNNING : 收到合法运动指令
    RUNNING --> IDLE : 寻零完成或失败 (标定模式)
    STANDING --> FAULT_DAMPING : 过扭矩触发 (软阈值 60ms / 1.6x 硬阈值 15ms)
    RUNNING --> FAULT_DAMPING : 过扭矩触发 (零跳变三次 S 曲线退刚度)
    FAULT_DAMPING --> ESTOP : 缓降满 1 s 后静止 350 ms 或总计 3 s
    FAULT_DAMPING --> IDLE : 收到 SZ 解除锁存
    ESTOP --> IDLE : 收到 SZ 或 USB 断开复位
```

---

## 相关文档

- [USB 电机控制协议](docs/USB_MOTOR_CONTROL.md)
- [USB FS CDC 配置与实测](docs/USB_FS_CDC.md)
- [1 号电机扭矩测试与自动寻零](docs/MOTOR1_HOMING.md)
- [历史串口 / UDP 压测记录](docs/LINK_BENCHMARK_2026-11-09.md)（原始数据归档在 `docs/measurements/`）

## 参与开发

建议使用独立分支提交变更。提交前运行宿主机测试并编译受影响的固件版本。涉及关节方向、限位或保护参数时，请在变更说明中区分离线测试与实机验证结果。参见 [CI 配置](.github/workflows/ci.yml)。
