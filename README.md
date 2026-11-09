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
- `F5`，选择 `Debug with OpenOCD`：当前编译、下载并自动运行 USB / USART1 原样回显 Demo。
  `USB and Serial Echo with OpenOCD` 是相同功能的明确命名入口，均使用 `build/Echo/DogH7.elf`。
- 电机固件调试单独选择 `Motor control with OpenOCD`：编译、下载 `build/Debug/DogH7.elf`，
  并停在 `main`；按 F5 继续后才会初始化外设并进入电机启动流程。

调试器使用上述用户目录中的 OpenOCD 和 GDB，无需填写 Windows 工具路径。

C/C++ 代码提示使用 `build/Echo/compile_commands.json`，与 F5 的回显固件一致；
同时配置了 Arm 编译器及备用头文件路径，避免 CMake Tools 选中 Debug 后漏掉回显源文件。
首次打开或克隆工程后先执行 `./scripts/build.sh Echo`，生成该编译数据库。
若编辑器仍显示旧的头文件错误，运行命令面板中的 `C/C++: Reset IntelliSense Database`，
再运行 `Developer: Reload Window`。需要查看电机固件的条件编译分支时，
将 `compileCommands` 改为 `build/Debug/compile_commands.json`，备用宏改为 `DOGH7_ECHO_DEMO=0`。

## USB 与 USART1 通信

当前 `Echo` 固件保留两条独立的原样回显通道。收到什么字节，就从同一通道返回相同字节，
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

CAN FD 电机底层、反馈解码、方向与减速换算保留在 `Debug` / `Release` 电机配置中。
当前 USB / USART1 Echo 模式仅用于通信验证；发送 `LA30B30E`、`VA0.3B0.3E` 只会原样返回，
不会控制电机。原 UDP 命令解析随网络功能一同移除。

A（1 号）电机外接 3 倍减速并反转方向，B（2 号）没有额外减速且方向不变。
`Core/Src/main.c` 中的 `MOTOR1_GEAR_RATIO=3.0f`、`MOTOR1_DIRECTION=-1.0f`，
`MOTOR2_GEAR_RATIO=1.0f`、`MOTOR2_DIRECTION=1.0f` 保持原值。

| 项目 | 1 号电机 | 2 号电机 |
| --- | --- | --- |
| 输出轴反馈角度 | −电机角度 ÷ 3 | 电机角度 |
| 输出轴目标 30° 对应电机角度 | −90° | 30° |
| 输出轴限位 | 0～45° | 0～45° |
| 输出轴速度上限 | 1 rad/s | 3 rad/s |

零位沿用电机保存的机械零位，未额外设置偏移。USART1 电机启动/错误诊断默认关闭，
可通过 `Core/Inc/main.h` 的 `MOTOR_UART_DIAGNOSTICS_ENABLED` 开启；不影响 Echo 配置。
