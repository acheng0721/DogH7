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
- `F5`，选择 `Debug with OpenOCD` 或 `USB Motor control with OpenOCD`：
  编译、下载并自动运行 USB 双电机控制固件，使用 `build/Debug/DogH7.elf`。
- `USB and Serial Echo with OpenOCD`：下载 USB / USART1 原样回显固件，跳过电机控制。

调试器使用上述用户目录中的 OpenOCD 和 GDB，无需填写 Windows 工具路径。
C/C++ 代码提示使用 `build/Debug/compile_commands.json`；首次打开先执行 `./scripts/build.sh Debug`。
若仍有旧的头文件错误，运行 `C/C++: Reset IntelliSense Database`，再运行 `Developer: Reload Window`。

## USB 与 USART1 通信

`Debug` / `Release` 通过 USB CDC 控制双电机，使用方法见下节。
`Echo` 固件保留两条独立的原样回显通道。收到什么字节，就从同一通道返回相同字节，
不追加消息前缀或换行，不解析电机命令，跳过电机启动与控制。

| 通道 | 引脚 / 接口 | 配置 |
| --- | --- | --- |
| 原生 USB FS CDC | 开发板 Type-C，PA11 / PA12 | Linux `/dev/ttyACM*`，FS 12 Mbit/s 线路速率 |
| USART1 | PA9 TX / PA10 RX，外接 USB 转串口 | 115200 baud，8N1 |

```bash
./scripts/flash.sh Echo
python3 -B tools/usb_echo.py --text 'hello USB FS'
python3 -B tools/benchmark_links.py --output measurements/serial-new.json
```

串口助手选择相应设备，关闭本地回显。USB 端口设置的 115200 只是 CDC 参数，不限制 USB 线路速率。
USB 复位或重新烧录后需要按实际设备编号重新打开连接。
完整 CubeMX 设置、USB 时钟修复与测试方法见 [USB FS CDC 使用说明](docs/USB_FS_CDC.md)。

W5500 功能已移除：SPI1、PA5 / PA6 / PA7、PB0 / PB1 均已从 `DogH7.ioc` 释放，
驱动、网络参数、UDP 控制/反馈/回显及电脑端网络控制工具已删除。
历史实测数据仍保留在 `measurements/`，此前的串口/UDP 对比见
[历史实测记录](docs/LINK_BENCHMARK_2026-11-09.md)，其中 UDP 数据对应移除前的固件。

## 电机代码与坐标

`Debug` / `Release` 已接入 USB 双电机控制；`Echo` 仍只原样回显，不控制电机。
首条有效运动命令前不会自动回零。电机初始化、CAN FD 广播、反馈、方向、减速比和限位继续使用原有实现。

| USB 命令 | 含义 |
| --- | --- |
| `LA10B20E` | A 到 10°、B 到 20°，均为输出轴角度 |
| `VA0.3B0.3E` | 两台输出轴速度 +0.3 rad/s，单次发送后持续执行到限位 |
| `SE` | 停止轨迹并保持位置，不失能 |
| `QE` | 查询两台电机的完整反馈 |

正常每 20 ms 返回一组完整反馈，A/B 各一行：

```text
[12340 ms] A(id=1) angle=+30.00 deg | speed=+0.300 rad/s | torque_motor=+1.250 Nm | temp=25 C | enabled=ON | status=0x0001 | faults=NONE | age=0 ms
[12340 ms] B(id=2) angle=+15.00 deg | speed=+0.300 rad/s | torque_motor=-0.500 Nm | temp=26 C | enabled=ON | status=0x0001 | faults=NONE | age=0 ms
```

以上是格式示例。角度和速度使用输出轴坐标，扭矩保留电机侧数值；故障位显示名称。
未收到回包显示 `NO_DATA`，超过 50 ms 未更新显示 `STALE`。
越界命令整条拒绝；速度命令保持有效，直到限位、停止命令或通信异常。
详细说明和异常含义见 [USB 双电机控制](docs/USB_MOTOR_CONTROL.md)。

```bash
./scripts/flash.sh Debug
python3 -B tools/usb_motor.py --device /dev/ttyACM0
python3 -B tools/usb_motor.py --device /dev/ttyACM0 --command LA5B5E --seconds 3
```

两台电机均以用户观察的顺时针为正方向：正速度顺时针转、反馈角度增加；负速度反之。
A（1 号）保留外接 3 倍减速，B（2 号）没有额外减速。
`Core/Src/main.c` 中 A 使用 `MOTOR1_GEAR_RATIO=3.0f`、`MOTOR1_DIRECTION=1.0f`，
B 使用 `MOTOR2_GEAR_RATIO=1.0f`、`MOTOR2_DIRECTION=-1.0f`。

| 项目 | 1 号电机 | 2 号电机 |
| --- | --- | --- |
| 输出轴反馈角度 | 电机角度 ÷ 3 | −电机角度 |
| 输出轴目标 30° 对应电机角度 | 90° | −30° |
| 输出轴限位 | 0～45° | 0～45° |
| 输出轴速度上限 | 1 rad/s | 3 rad/s |

零位沿用电机保存的机械零位，未额外设置偏移。USART1 电机启动/错误诊断默认关闭，
可通过 `Core/Inc/main.h` 的 `MOTOR_UART_DIAGNOSTICS_ENABLED` 开启；不影响 Echo 配置。
