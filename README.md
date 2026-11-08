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
- `F5`，选择 `Debug with OpenOCD`：编译、下载并停在 `main`，开始调试。

调试器使用上述用户目录中的 OpenOCD 和 GDB，无需填写 Windows 工具路径。

## 串口角度反馈

USART1 使用 **115200 baud、8 数据位、无校验、1 停止位、无流控**。
板上 PA9（TX）接 USB 转串口的 RX，并连接 GND。

每 100 ms 输出一行两台电机外部输出轴的实际角度，单位为度，保留三位小数。
输出格式示例：

```text
M1=+12.345deg,M2=+23.456deg
```

`M1`、`M2` 分别对应 CAN 节点 ID 1、2。未收到反馈，或反馈超过 50 ms
没有更新时，对应位置显示 `NA`，例如 `M1=NA,M2=+23.456deg`。
启动重试期间也会处理并发送角度反馈。

反馈帧 Byte0~1 的 16 位位置值先解码成电机角度，再除以外接减速比并乘方向系数，
得到外部输出轴角度。CAN 位置映射仍使用 `MOTOR_THETA_MIN/MAX`
（当前为 -12.5～12.5 rad），需要与电机保存的 CAN COM Theta MIN/MAX 一致。

## 外接减速比与位置命令

A（1 号）电机外接 3 倍减速，并反转方向：输出轴正转 1 圈，对应电机反转 3 圈。
B（2 号）电机没有额外减速，方向保持不变。在 `Core/Src/main.c` 中配置：
`MOTOR1_GEAR_RATIO=3.0f`、`MOTOR1_DIRECTION=-1.0f`，
`MOTOR2_GEAR_RATIO=1.0f`、`MOTOR2_DIRECTION=1.0f`。

串口角度反馈和 `L` 位置命令统一使用**外部输出轴角度**：

| 项目 | 1 号电机 | 2 号电机 |
| --- | --- | --- |
| 串口显示 | −电机角度 ÷ 3 | 电机角度 |
| 输出轴目标 30° | 电机目标 −90° | 电机目标 30° |
| 输出轴限位 | 0～45°，对应电机 −135～0° | 0～45° |

例如发送 `LA30B30E`，表示两个外部输出轴都到 30°。零位沿用电机保存的机械零位，
仅换算外接减速比和方向，不额外设置零点偏移。

`V` 速度命令同样按输出轴 rad/s 解释。为保持原来的电机侧 3 rad/s 速度上限，
1 号输出轴速度及位置斜坡最高为 1 rad/s，2 号最高为 3 rad/s。
例如 `VA1B1E` 表示两个输出轴均以 1 rad/s 运动，对应 A 电机 −3 rad/s、B 电机 +1 rad/s，
仍受输出轴 0～45° 限位约束。

启动和错误日志默认关闭；需要诊断时，可将 `Core/Inc/main.h` 中的
`MOTOR_UART_DIAGNOSTICS_ENABLED` 改为 `1` 后重新编译。
