# DogH7

STM32H743ZIT6 工程，使用 CMake + Ninja + Arm GNU Toolchain 编译，
通过 ST-Link / SWD 和 OpenOCD 烧录。已在 Ubuntu 22.04 x86_64 上验证。

## 安装 Linux 工具

在工程根目录执行一次：

```bash
./scripts/setup-linux.sh
```

安装脚本使用 Ubuntu/Debian 的 APT 软件源，把编译器、newlib、Ninja、
OpenOCD 和 GDB 安装到 `~/.local/share/dogh7-tools/`，无需 sudo。
需要系统已有 CMake 3.22 或更新版本；其他发行版可自行安装同类工具。
本机已经完成安装。若软件源索引过期，先执行 `sudo apt-get update`。

编译脚本和 CMake presets 会自动找到这些工具。若希望在终端直接调用工具：

```bash
export PATH="$HOME/.local/share/dogh7-tools/bin:$PATH"
```

## 编译

```bash
./scripts/build.sh             # Debug
./scripts/build.sh Release     # Release
```

输出位于 `build/Debug/` 或 `build/Release/`：

- `DogH7.elf`：ELF 格式固件，Debug 版本包含调试信息。
- `DogH7.bin`、`DogH7.hex`：可供其他烧录工具使用的固件。
- `DogH7.map`：链接结果及内存分布。

首次编译时，脚本会把从 Windows 拷贝过来的旧构建目录备份为
`build/Debug.backup.<时间>.<进程号>/`，然后重新配置。

也可以直接使用 CMake：

```bash
cmake --preset Debug
cmake --build --preset Debug
```

## 连接与烧录

给开发板供电，将 ST-Link 的 SWDIO、SWCLK、GND 接到开发板对应引脚，
并按所用 ST-Link 的要求连接 3.3V 电压参考。默认配置不要求连接 NRST。
OpenOCD 配置位于 `openocd.cfg`，使用 1 MHz SWD。

```bash
./scripts/build.sh
cmake --build --preset CheckConnection  # 检查 ST-Link 和芯片连接
./scripts/flash.sh                      # 编译、烧录、校验并复位运行 Debug 固件
./scripts/flash.sh Release              # 编译并烧录 Release 固件
```

配置完成后，`cmake --build --preset Flash` 也可以编译并烧录 Debug 固件。

如果 USB 已识别 ST-Link，但 OpenOCD 提示访问权限不足，安装软件包自带的
udev 规则，然后拔插 ST-Link：

```bash
sudo install -m 644 "$HOME/.local/share/dogh7-tools/lib/udev/rules.d/60-openocd.rules" /etc/udev/rules.d/60-openocd.rules
sudo udevadm control --reload-rules
```

本机已有 ST-Link 的 udev 规则，当前用户的访问权限已验证。

## VS Code

工程已配置 CMake Tools、C/C++ 和 Cortex-Debug，并提供扩展推荐。

- `Ctrl+Shift+B`：编译 Debug。
- “终端 → 运行任务 → Flash with OpenOCD”：编译并烧录。
- “终端 → 运行任务 → Check ST-Link connection”：检查连接。
- `F5`，选择 `Debug with OpenOCD`：当前编译、下载并自动运行 UDP 原样回显 Demo。
  `UDP Echo with OpenOCD` 是相同功能的明确命名入口，均使用 `build/Echo/DogH7.elf`。
- 电机固件调试单独选择 `Motor control with OpenOCD`：编译、下载 `build/Debug/DogH7.elf`，
  并停在 `main`；按 F5 继续后才会初始化外设并进入电机启动流程。

调试器使用上述用户目录中的 OpenOCD 和 GDB，无需填写 Windows 工具路径。

## W5500 UDP 控制和角度反馈

先验证通信可烧录独立的 **UDP 原样回显 Demo**：
`./scripts/flash.sh Echo`。电脑发送什么字节，板子就返回相同字节；此版本跳过电机启动和控制。
Packet Sender 设置及完整步骤见 [UDP 回显 Demo](docs/UDP_ECHO_DEMO.md)。
恢复电机控制使用 `./scripts/flash.sh Debug`。以下内容对应正常电机固件。

电机命令改为通过 W5500 网口接收，USART1 不再接收控制命令。
接线、CubeMX 设置、电脑网卡配置及调试步骤见 [W5500 UDP 使用说明](docs/W5500_UDP.md)。

- 下位机：`192.168.10.50:5000`，掩码 `255.255.255.0`。
- 电脑有线网卡：`192.168.10.100/24`，测试程序本地 UDP 端口为 `5001`。
- 每个 UDP 数据包包含一条完整命令，如 `LA30B30E`、`VA0.3B0.3E`。
- SPI1 为 20 MHz，GPIO 输出速度 Medium；角度反馈目标周期 5 ms（200 Hz），CAN 控制周期为 5 ms。
- 电脑测试程序默认每 5 ms 重发速度命令，`--interval 0.1` 可改回 100 ms；500 ms 未收到有效命令时停止速度目标推进并保持位置。
- W5500 RX/TX 各 16 KiB，UDP 驱动支持 512 字节数据包；电机命令当前仍为 A/B 两轴，12 轴协议及 CAN 分组需另行扩展。

在工程根目录运行电脑测试程序：

```bash
python3 tools/motor_udp.py --command LA10B10E
python3 tools/motor_udp.py --command VA0.3B0.3E --duration 1
```

收到有效命令且电机启动完成后，按 5 ms 目标周期向命令源 IP 和源端口返回实际输出轴角度：

```text
M1=+12.345deg,M2=+23.456deg
```

`M1`、`M2` 对应 CAN 节点 ID 1、2。未收到反馈或反馈超过 50 ms 未更新时显示 `NA`。
角度依据反馈帧 Byte0~1 的 16 位位置值解码，再换算减速比和方向。
CAN 位置映射仍为 -12.5～12.5 rad，须与电机保存的参数一致。

## 外接减速比与位置命令

A（1 号）电机外接 3 倍减速，并反转方向：输出轴正转 1 圈，对应电机反转 3 圈。
B（2 号）电机没有额外减速，方向保持不变。在 `Core/Src/main.c` 中配置：
`MOTOR1_GEAR_RATIO=3.0f`、`MOTOR1_DIRECTION=-1.0f`，
`MOTOR2_GEAR_RATIO=1.0f`、`MOTOR2_DIRECTION=1.0f`。

UDP 角度反馈和 `L` 位置命令统一使用**外部输出轴角度**：

| 项目 | 1 号电机 | 2 号电机 |
| --- | --- | --- |
| UDP 显示 | −电机角度 ÷ 3 | 电机角度 |
| 输出轴目标 30° | 电机目标 −90° | 电机目标 30° |
| 输出轴限位 | 0～45°，对应电机 −135～0° | 0～45° |

例如发送 `LA30B30E`，表示两个外部输出轴都到 30°。零位沿用电机保存的机械零位，
仅换算外接减速比和方向，不额外设置零点偏移。

`V` 速度命令同样按输出轴 rad/s 解释。为保持原来的电机侧 3 rad/s 速度上限，
1 号输出轴速度及位置斜坡最高为 1 rad/s，2 号最高为 3 rad/s。
例如 `VA1B1E` 表示两个输出轴均以 1 rad/s 运动，对应 A 电机 −3 rad/s、B 电机 +1 rad/s，
仍受输出轴 0～45° 限位约束。

USART1 仅保留可选启动/错误诊断，默认关闭；需要诊断时，可将 `Core/Inc/main.h` 中的
`MOTOR_UART_DIAGNOSTICS_ENABLED` 改为 `1` 后重新编译。
