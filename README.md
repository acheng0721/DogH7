# DogH7

STM32H743ZIT6 工程，使用 CMake + Ninja + Arm GNU Toolchain 编译，
通过 ST-Link / SWD 和 OpenOCD 烧录。已在 Ubuntu 22.04 x86_64 上验证。

## 上传工程

每次固定执行同一条命令，按提示自己填写版本名称，再输入 GitHub username 和 token：

```bash
bash /home/acheng/STM32Code/DogH7/scripts/upload.sh
```

脚本不自动生成版本名称，不保存 token。没有文件修改时跳过提交，仍可重试上传已有提交。

本机已沿用原上传仓库的提交历史、远端地址和 `main` 分支。每次上传使用下面的固定流程，
将提交说明改成自己填写的版本名称：

```bash
cd /home/acheng/STM32Code/DogH7
git add -A
git commit -m "自己填写的版本名称"
GIT_ASKPASS= GIT_TERMINAL_PROMPT=1 git -c credential.helper= push origin main
```

最后一行会在终端请求 GitHub Username 和 Password；Username 填 GitHub 用户名，
Password 填 Personal Access Token，输入 token 时不会显示字符。
该命令为本次推送关闭凭据助手，不通过凭据助手读取或保存 token。
没有文件修改或只需重试上传时，直接运行最后一行即可。
`build/` 和 `DogH7-upload/` 不参与上传；仓库初始化、地址和分支配置无需重复执行。

## 安装 Linux 工具

在工程根目录执行一次：

```bash
./scripts/setup-linux.sh
```

安装脚本使用 Ubuntu/Debian 的 APT 软件源，把编译器、newlib、Ninja、
OpenOCD 和 GDB 安装到 `~/.local/share/dogh7-tools/`，无需 sudo。
需要系统已有 CMake 3.22 或更新版本；其他发行版可自行安装同类工具。
若软件源索引过期，先执行 `sudo apt-get update`。

本机环境于 2026-11-13 配置并验证：CMake 3.22.1、Arm GCC 10.3.1、
Ninja 1.10.1、OpenOCD 0.11.0、GDB 12.1。Debug / Release / Echo 均编译通过，
`python3 -B tests/run_host_tests.py` 全部通过。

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

首次使用硬件前，执行以下命令安装 OpenOCD 的 ST-Link 规则及本工程
USB CDC 串口（0483:5740）的 udev 规则。请使用普通用户执行，
脚本会通过 sudo 请求本机密码；安装完成后拔插 ST-Link 和开发板 USB：

```bash
./scripts/setup-usb.sh
```

本机已安装上述 udev 规则，当前用户已属于 `plugdev` 组。
电脑识别 ST-Link 并不代表 SWD 已连通；请使用连接检查任务确认芯片是否能被识别。

## VS Code

工程已配置 CMake Tools、C/C++ 和 Cortex-Debug，并提供扩展推荐。

- `Ctrl+Shift+B`：编译 Debug。
- “终端 → 运行任务 → Flash with OpenOCD”：编译并烧录。
- “终端 → 运行任务 → Check ST-Link connection”：检查连接。
- `F5`，选择 `Debug with OpenOCD`：编译、下载 Debug 固件并停在 `main`，
  按 `F5` 继续运行，使用 `build/Debug/DogH7.elf`。
- `USB Motor control with OpenOCD`：编译、下载并自动运行 USB 三电机控制固件。
- `USB Echo with OpenOCD`：下载 USB 原样回显固件，跳过电机控制。
- `Attach with OpenOCD (no download)`：连接已有固件，不重新烧录；
  调试符号使用当前 Debug ELF，需与板内固件一致。

调试器使用上述用户目录中的 OpenOCD 和 GDB，无需填写 Windows 工具路径。
C/C++ 代码提示使用 `build/Debug/compile_commands.json`；首次打开先执行 `./scripts/build.sh Debug`。
若仍有旧的头文件错误，运行 `C/C++: Reset IntelliSense Database`，再运行 `Developer: Reload Window`。

### OpenOCD 连接失败时

查看 VS Code 的“终端 → gdb-server”，其中包含实际的服务器错误；
调试配置也已开启 `showDevDebugOutput: raw`，用于保留完整 GDB 交互。

- 出现异常版本号（如 `V0J4S0`）或 USB 传输错误时，先结束调试，拔插 ST-Link USB。
- 出现 `STLINK_JTAG_GET_IDCODE_ERROR` 或 `init mode failed` 时，检查开发板供电、
  共地以及 SWDIO → PA13、SWCLK → PA14 的连接；只重装插件不能恢复 SWD 接线。
- 若仍无法连接，将 ST-Link 的 NRST 接到开发板 NRST，然后选择
  `Debug under reset (NRST required)`。该配置使用 100 kHz SWD，并在复位下连接。
  也可先运行 `Check ST-Link under reset (NRST required)` 任务；检查成功后会复位运行固件。
  未接 NRST 时请使用普通调试配置。

## USB 通信

`Debug` / `Release` 通过 USB CDC 控制三电机，使用方法见下节。
`Echo` 固件通过原生 USB 原样回显。收到什么字节，就返回相同字节，
不追加消息前缀或换行，不解析电机命令，跳过电机启动与控制。

| 通道 | 引脚 / 接口 | 配置 |
| --- | --- | --- |
| 原生 USB FS CDC | 开发板 Type-C，PA11 / PA12 | Linux `/dev/ttyACM*`，FS 12 Mbit/s 线路速率 |

```bash
./scripts/flash.sh Echo
python3 -B tools/usb_echo.py --text 'hello USB FS'
```

串口助手选择相应设备，关闭本地回显。USB 端口设置的 115200 只是 CDC 参数，不限制 USB 线路速率。
USB 复位或重新烧录后需要按实际设备编号重新打开连接。
完整 CubeMX 设置、USB 时钟修复与测试方法见 [USB FS CDC 使用说明](docs/USB_FS_CDC.md)。

USART1 已从 CubeMX 和代码移除，PA9 / PA10 已释放；通信仅使用 USB CDC。

W5500 功能已移除：SPI1、PA5 / PA6 / PA7、PB0 / PB1 均已从 `DogH7.ioc` 释放，
驱动、网络参数、UDP 控制/反馈/回显及电脑端网络控制工具已删除。
历史实测数据仍保留在 `measurements/`，此前的串口/UDP 对比见
[历史实测记录](docs/LINK_BENCHMARK_2026-11-09.md)，其中 UDP 数据对应移除前的固件。

## 电机代码与坐标

`Debug` / `Release` 已接入 USB 三电机控制；`Echo` 仍只原样回显，不控制电机。
首条有效运动命令前不会自动回零。电机初始化、CAN FD 广播、反馈、方向和减速比继续使用原有实现。

| USB 命令 | 含义 |
| --- | --- |
| `AL10V0.3BL20V0.3CL0V0.3E` | 各轴以 0.3 rad/s 到目标角度并保持 |
| `LA10B20C20E` | 兼容旧位置命令，沿用各轴当前配置速度 |
| `VA0.3B0.3C0.3E` | 三台输出轴速度 +0.3 rad/s，单次发送后持续执行到限位 |
| `SE` | 停止轨迹并保持位置，不失能 |
| `QE` | 查询三台电机的完整反馈 |

位置＋速度命令格式为 `AL<角度>V<速度>BL<角度>V<速度>CL<角度>V<速度>E`，例如：

```text
AL0V0.3BL0V0.3CL0V0.3E
AL60V0.3BL60V0.3CL-20V0.3E
```

角度单位为度，A/B 范围 0～90°，C 为 −35～35°。位置速度是正的幅值，
A 最大 1 rad/s，B/C 最大 3 rad/s；方向由当前位置参考与目标决定。零速度、负速度或越界参数整条拒绝。
参考每 5 ms 按各轴速度匀速推进，不使用加减速规划；最后一步对齐目标，到位后零速保持。
之前的 `LA30VA0.3LB30VB0.3LC30VC0.3E` 仍兼容。旧格式 `LA10B20C20E` 仍可用，沿用各轴当前配置速度，启动默认是输出轴 20°/s。
相同命令重复发送不会重新从反馈位置起步。`SE` 停止轨迹并保持位置。
串口助手使用 Plain 文本发送模式。

正常每 20 ms 返回一组完整反馈，A/B/C 各一行：

```text
[12340 ms] A(id=1) angle=+30.00 deg | speed=+0.300 rad/s | torque_motor=+1.250 Nm | temp=25 C | enabled=ON | status=0x0001 | faults=NONE | age=0 ms
[12340 ms] B(id=2) angle=+15.00 deg | speed=+0.300 rad/s | torque_motor=-0.500 Nm | temp=26 C | enabled=ON | status=0x0001 | faults=NONE | age=0 ms
[12340 ms] C(id=3) angle=+20.00 deg | speed=+0.300 rad/s | torque_motor=-0.500 Nm | temp=26 C | enabled=ON | status=0x0001 | faults=NONE | age=0 ms
```

以上是格式示例。角度和速度使用输出轴坐标，扭矩保留电机侧数值；故障位显示名称。
未收到回包显示 `NO_DATA`，超过 50 ms 未更新显示 `STALE`。
越界命令整条拒绝；速度命令保持有效，直到限位、停止命令或通信异常。
详细说明和异常含义见 [USB 三电机控制](docs/USB_MOTOR_CONTROL.md)。

```bash
./scripts/flash.sh Debug
python3 -B tools/usb_motor.py --device /dev/ttyACM0
python3 -B tools/usb_motor.py --device /dev/ttyACM0 --command LA5B5C5E --seconds 3
```

A/B 均以用户观察的顺时针为正方向，C 暂按与 B 相同的安装方向配置：正速度顺时针转、反馈角度增加；负速度反之。
A（1 号）保留外接 3 倍减速，B（2 号）和 C（3 号）没有额外减速。
`Core/Src/main.c` 中 A 使用 `MOTOR1_GEAR_RATIO=3.0f`、`MOTOR1_DIRECTION=1.0f`，
B 使用 `MOTOR2_GEAR_RATIO=1.0f`、`MOTOR2_DIRECTION=-1.0f`；
C 默认 `MOTOR3_ID=3`、`MOTOR3_GEAR_RATIO=1.0f`、`MOTOR3_DIRECTION=-1.0f`。
C 暂用与 B 相同的通信映射，需核对实机型号、方向及减速比。
运动命令必须带齐 A/B/C；旧的仅含 A/B 的命令会返回 `ERR FORMAT`。
三台均有近期无故障反馈后才接受运动，任一台掉线会停止全部轨迹。

| 项目 | A（ID 1） | B（ID 2） | C（ID 3，暂定） |
| --- | --- | --- | --- |
| 输出轴反馈角度 | 电机角度 ÷ 3 | −电机角度 | −电机角度 |
| 输出轴目标 30° 对应电机角度 | 90° | −30° | −30° |
| 输出轴限位 | 0～90° | 0～90° | −35～35° |
| 输出轴速度上限 | 1 rad/s | 3 rad/s | 3 rad/s |

零位沿用电机保存的机械零位，未额外设置偏移。
