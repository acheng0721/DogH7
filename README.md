# DogH7 — STM32H743 四足机器狗底层运动控制固件

[![CI](https://github.com/acheng0721/DogH7/actions/workflows/ci.yml/badge.svg)](https://github.com/acheng0721/DogH7/actions/workflows/ci.yml)

基于 **STM32H743ZIT6** 的 12 自由度四足机器人底层实时控制固件：双路 5 Mbps **FDCAN**（每 5 ms 广播 64 字节 MIT 控制帧）、**USB FS CDC** 高速双向通信、**USART1 维特 IMU** 姿态融合、**I2C1 VL53L0X** 测距，以及可在 Linux 宿主机脱离硬件全量运行的 **Mock 状态机单元测试框架**。

---

## 一、四层分层架构

工程遵循企业级嵌入式分层规范，单向依赖 `App → Middleware → Drivers → BSP`，上层严禁直接包含 `stm32h7xx_hal.h` 或调用 `HAL_*`：

```text
DogH7/
├── App/                      # 应用层（零 HAL 依赖，100% 宿主机可测）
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
├── Core/                     # STM32CubeMX 外设初始化（main.c 仅 142 行薄入口）
├── tests/                    # 宿主机 C（ASan+UBSan）与 Python 全量单元测试
├── tools/                    # 上位机调试、站立、步态与 RViz 可视化脚本
├── scripts/                  # Linux 工具链安装、编译、ST-Link / DAP 烧录脚本
└── docs/                     # 通信协议、标定说明与历史链路压测归档（docs/measurements/）
```

### 设备状态机（`App/Src/dog_fsm.c`）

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
    FAULT_DAMPING --> ESTOP : 落稳静止 350ms 或满 3000ms 卸力锁存
    FAULT_DAMPING --> IDLE : 收到 SZ 解除锁存
    ESTOP --> IDLE : 收到 SZ 或 USB 断开复位
```

---

## 二、快速上手（编译、单测、烧录）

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
直接编译并链接真实的 `Drivers/`、`Middleware/`、`App/` 源码，开启 `-Wall -Wextra -Werror -fsanitize=address,undefined` 运行全量 C + Python 测试（含基于 `motor_mock.c` 的完整状态机仿真测试 `test_dog_fsm_mock.c`）：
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
  ./scripts/dap-connect.sh <DAP_IP>        # Wi-Fi USBIP 模式先挂载（接收器模式跳过）
  ./scripts/flash-dap.sh --check           # 检查无线 SWD 连接
  ./scripts/flash-dap.sh Debug             # 编译并烧录（干扰大可加 DAP_SWD_KHZ=500）
  ```
- **VS Code**：`Ctrl+Shift+B` 编译，`F5` 选择 `USB Motor control with OpenOCD` 或 `USB Motor control with DAP-WL-ESP` 下载并运行。

---

## 三、硬件接口与 12 轴 URDF 坐标定义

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
| **膝关节** | `A` / `D` / `a` / `d` | 3:1 | `+60°`（贴紧大腿） | `-30° ~ +60°` | `18.0 / 0.55` | `8.0 Nm`（输出 24 Nm） |
| **大腿俯仰** | `B` / `E` / `b` / `e` | 1:1 | `0°`（竖直向下） | `-90° ~ 0°` | `90.0 / 4.00` | `28.0 Nm` |
| **髋侧摆** | `C` / `F` / `c` / `f` | 1:1 | `0°`（腿面竖直） | `-90° ~ +90°` | `90.0 / 4.00` | `18.0 Nm` |

---

## 四、USB 通信指令与上位机工具

| USB 指令 | 说明 |
| :--- | :--- |
| `AL14.0BL-49.0...fL1.2Z` | 12 轴 MIT 纯 PD 角度控制（`V_ref = 0`） |
| `AL14.0V0.3BL-49.0V0.3...Z` | 12 轴位置 + 指定速度匀速斜坡推进 |
| `VA0.3B0.3...f0.3Z` / `<轴>V<速度>Z` | 12 轴速度控制 / 单轴电机侧原生速度调试 |
| `SZ` | 急停保持当前位置（同时用于解除过扭矩锁存） |
| `QZ` | 立即查询 12 轴完整状态 + IMU 数据 |
| `ZEROA` ～ `ZEROf` | 静止 250 ms 后将对应电机当前位置写入驱动器 Flash 零位 |
| `LZ` / `LD<轴>Z` / `LDZ` / `LCZ` | 导出 12 轴 100 Hz 跟踪误差统计 / CSV 波形 / 清空缓存 |

常用上位机命令：
```bash
python3 -B tools/usb_motor.py --device /dev/ttyACM0 --command QZ
./scripts/run_dog_stand.sh --device /dev/ttyACM0 --hold-s 3
./scripts/run_leg_gait.sh --device /dev/ttyACM0
```

更多细节文档：
- [USB 电机控制协议](docs/USB_MOTOR_CONTROL.md)
- [USB FS CDC 配置与实测](docs/USB_FS_CDC.md)
- [单腿步态说明](docs/SINGLE_LEG_GAIT.md)
- [1 号电机扭矩测试与自动寻零](docs/MOTOR1_HOMING.md)
- [历史串口 / UDP 压测记录](docs/LINK_BENCHMARK_2026-11-09.md)（原始数据归档在 `docs/measurements/`）

---

## 五、规范 Git 开发与上传流程

推荐按特性分支开发并打阶段性 Tag，保持 `main` 始终可编译、可过单测：

```bash
# 1. 新建特性分支开发并按职责拆分提交
git checkout -b feat/<feature-name>
git add <files>
git commit -m "refactor(arch): ..."

# 2. 推送分支（终端按提示输入 GitHub 用户名与 Personal Access Token，不缓存凭据）
GIT_ASKPASS= GIT_TERMINAL_PROMPT=1 git -c credential.helper= push -u origin feat/<feature-name>

# 3. CI 与实机验证通过后合入 main 并打 Tag
git checkout main
git merge --no-ff feat/<feature-name>
git tag -a v2.0-arch -m "Phase 1.1 layered architecture"
GIT_ASKPASS= GIT_TERMINAL_PROMPT=1 git -c credential.helper= push origin main --tags
```
