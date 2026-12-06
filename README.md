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

### DAP-WL-ESP 远程无线烧录

工程同时保留 ST-Link 配置并新增 CMSIS-DAP 配置 `openocd-dap.cfg`（默认 1 MHz SWD，不要求连接 NRST）。
接线方式：将 DAP-WL-ESP 目标端接到开发板 `SWDIO → PA13`、`SWCLK → PA14`、`GND → GND`（按模块要求连接 `3.3V` 电平参考）。

1. **方式一：配对 USB 接收器模式**（电脑端插无线接收器 Dongle）
   - 插上接收器并确保两端已无线配对，直接执行下方烧录命令即可。
2. **方式二：Wi-Fi + USBIP 远程挂载模式**（单模块接入同一 Wi-Fi 局域网）
   - 先挂载远端无线 DAP 为本机虚拟 USB CMSIS-DAP（首次需要 `sudo` 密码加载 `vhci-hcd`）：
     ```bash
     ./scripts/dap-connect.sh <DAP的IP或dap.local>
     ./scripts/dap-connect.sh --status    # 查看挂载状态与 lsusb
     ./scripts/dap-connect.sh --detach    # 用完后断开挂载
     ```

连接就绪后，使用以下命令检查连接并远程烧录：

```bash
./scripts/flash-dap.sh --check             # 检查无线 SWD 是否识别到 STM32H743
./scripts/flash-dap.sh                     # 编译并烧录 Debug 固件
./scripts/flash-dap.sh Release             # 编译并烧录 Release 固件
DAP_SWD_KHZ=500 ./scripts/flash-dap.sh     # Wi-Fi 干扰较大时可降低 SWD 速率
```

若遇到 USB/HID 权限不足，执行一次 `./scripts/setup-usb.sh` 更新 `70-dogh7-usb.rules` 后重新插拔或重新挂载。
在 VS Code 中也可直接运行任务 `Check DAP-WL-ESP connection` / `Flash with DAP-WL-ESP (OpenOCD)`，或按 `F5` 选择 `USB Motor control with DAP-WL-ESP` / `Debug with DAP-WL-ESP`。

## VS Code

工程已配置 CMake Tools、C/C++ 和 Cortex-Debug，并提供扩展推荐。

- `Ctrl+Shift+B`：编译 Debug。
- “终端 → 运行任务 → Flash with OpenOCD”：编译并烧录。
- “终端 → 运行任务 → Check ST-Link connection”：检查连接。
- `F5`，选择 `Debug with OpenOCD`：编译、下载 Debug 固件并停在 `main`，
  按 `F5` 继续运行，使用 `build/Debug/DogH7.elf`。
- `USB Motor control with OpenOCD`：编译、下载并自动运行 USB 六电机控制固件。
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

`Debug` / `Release` 通过 USB CDC 控制六电机，使用方法见下节。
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

`Debug` / `Release` 已接入双路 CAN FD（FDCAN1 + FDCAN2）USB 12 电机控制；`Echo` 仍只原样回显。
- **FDCAN1（PD0 RX / PD1 TX）**：控制前腿 6 台电机，总线上 CAN ID 为 `1～6`，对应协议轴 `A～C`（左前腿 1～3）、`D～F`（右前腿 4～6），反馈上报 `id=1～6`。
- **FDCAN2（PB12 RX / PB13 TX）**：控制后腿 6 台电机，总线上 CAN ID 同样设为 `1～6`（走 `0x20` 广播帧），对应协议轴 `a～c`（左后腿 7～9）、`d～f`（右后腿 10～12），反馈上报统一映射为 `id=7～12`。
后腿 `a～c`、`d～f` 分别沿用左前腿 `A～C`、右前腿 `D～F` 的减速比、方向系数、限位和 MIT 增益。
首条有效运动命令前不会自动回零。

| 电机 / 腿部 / 总线与节点 ID | 上报 ID | 输出轴限位 | 外接减速比 | 方向系数 | 输出轴速度上限 |
| --- | --- | --- | --- | --- | --- |
| A / 左前膝 / FDCAN1 ID=1 | 1 | 0～90° | 3 | +1 | 1 rad/s |
| B / 左前髋俯仰 / FDCAN1 ID=2 | 2 | 0～90° | 1 | −1 | 3 rad/s |
| C / 左前髋侧摆 / FDCAN1 ID=3 | 3 | −35～35° | 1 | −1 | 3 rad/s |
| D / 右前膝 / FDCAN1 ID=4 | 4 | 0～90° | 3 | −1 | 1 rad/s |
| E / 右前髋俯仰 / FDCAN1 ID=5 | 5 | 0～90° | 1 | +1 | 3 rad/s |
| F / 右前髋侧摆 / FDCAN1 ID=6 | 6 | −35～35° | 1 | −1 | 3 rad/s |
| a / 左后膝 / FDCAN2 ID=1 | 7 | 0～90° | 3 | +1 | 1 rad/s |
| b / 左后髋俯仰 / FDCAN2 ID=2 | 8 | 0～90° | 1 | −1 | 3 rad/s |
| c / 左后髋侧摆 / FDCAN2 ID=3 | 9 | −35～35° | 1 | −1 | 3 rad/s |
| d / 右后膝 / FDCAN2 ID=4 | 10 | 0～90° | 3 | −1 | 1 rad/s |
| e / 右后髋俯仰 / FDCAN2 ID=5 | 11 | 0～90° | 1 | +1 | 3 rad/s |
| f / 右后髋侧摆 / FDCAN2 ID=6 | 12 | −35～35° | 1 | −1 | 3 rad/s |

角度为输出轴度数，速度为输出轴 rad/s。机械零位沿用电机保存的零位。
方向系数及减速比在 `Core/Src/main.c` 中配置。
输出轴角度 = 电机角度 × 方向系数 ÷ 外接减速比。

| USB 命令 | 含义 |
| --- | --- |
| `AL30BL30CL30DL30EL30FL30aL30bL30cL30dL30eL30fL30Z` | **MIT 纯 PD 角度控制**：12 轴直接下发目标角度（速度前馈为 0） |
| `AL30V0.3BL30V0.3CL30V0.3DL30V0.3EL30V0.3FL30V0.3aL30V0.3bL30V0.3cL30V0.3dL30V0.3eL30V0.3fL30V0.3Z` | **位置+速度控制**：12 轴按各自指定速度匀速推进到目标角度，到位后保持 |
| `VA0.3B0.3C0.3D0.3E0.3F0.3a0.3b0.3c0.3d0.3e0.3f0.3Z` | **速度控制**：12 轴以指定有符号速度持续运动到各自限位 |
| `SZ` | 停止全部轨迹并保持位置，不失能 |
| `QZ` | 查询 12 台电机的完整反馈（`A(id=1)`～`f(id=12)`） |
| `ZEROA` ～ `ZEROF`、`ZEROa` ～ `ZEROf` | 将对应电机当前位置设为零位，写入该电机的 Flash |

位置控制同时支持无 `V`（MIT 纯 PD 直发）和带 `V`（匀速斜坡推进）两种格式，按 `A B C D E F a b c d e f` 顺序带齐 12 轴，最后用 **Z** 结束（单条命令内不可混用带 `V` 与不带 `V`）。
**E 表示 5 号电机，不再作为结束符；旧三电机/六电机协议不再接受。**
所有运动指令必须带齐 12 轴，参数全部通过后才一起更新。
想只动某一台时，其他轴填写各自要保持的目标角度。

```text
AL0BL0CL0DL0EL0FL0aL0bL0cL0dL0eL0fL0Z
AL30V0.3BL30V0.3CL30V0.3DL30V0.3EL30V0.3FL30V0.3aL30V0.3bL30V0.3cL30V0.3dL30V0.3eL30V0.3fL30V0.3Z
```

位置速度必须为正数，运动方向由当前位置参考与目标决定。零速度、负速度、越界参数整条拒绝。
某轴实际角度超出原软件限位超过 5° 时，固件拒绝整条运动指令并返回 `ERR POS_LIMIT <轴>`。在 5° 余量内可按指定速度返回原范围。位置指令可设的目标仍按原限位校验。
每 5 ms 按指定速度匀速推进位置参考，不使用 T 型加减速规划；最后一步对齐目标，到位后零速保持。
底层使用 MIT 位置、速度前馈，Kp=30、Kd=2、前馈扭矩=0。
相同命令重复发送不会重新从反馈位置起步，运动中可修改目标和速度。
串口助手使用 Plain 文本发送模式，不加内部空格。

六台均完成初始化且有 50 ms 内的无故障反馈后才接受运动；任一台掉线或故障会停止全部轨迹。
CAN ID 应分别配置为 1～6。电机零位由上位机显式发送 `ZEROA` ～ `ZEROF` 设置。
每 5 ms 发送一帧 64 字节 CAN FD 广播，使用前六个槽位。
正常每 20 ms 返回 A～F 六行反馈，角度和速度使用输出轴坐标，扭矩保留电机侧数值。
未收到回包显示 `NO_DATA`，超过 50 ms 未更新显示 `STALE`。
详细协议、反馈字段和异常含义见 [USB 六电机控制](docs/USB_MOTOR_CONTROL.md)。

1 号单电机标定使用独立固件：
`bash /home/acheng/STM32Code/DogH7/scripts/flash.sh Motor1Calibration`。
该版本只初始化和控制 1 号，不等待其余五台反馈。
当前单电机标定配置使用外接 3:1 减速机构。发送 `QZ` 可确认 `CAL A gear=+3.000`。
六电机 Debug / Release 继续采用原倍率。
在空行程发送 `VA-0.3Z` 测正常扭矩，根据匀速段峰值手动选 T。自动找零指令为 `HAT<接触扭矩>V<速度>D<最大行程>M<中止扭矩>Z`。
寻零先在 250 ms 内缓升到目标速度，确认起步且实际向负方向走满 5° 后才启用触零阈值 T。扭矩绝对值超过 T 就记录实际角度，切换到中性输出并保留 `DONE` 结果。软件零点通过独立指令 `OAZ` 设置。
运动期间约每 20 ms 打印 1 号电机的实际输出轴角度、速度、电机侧扭矩和本次峰值。静止时可用 `QZ` 查询。
T/M 使用电机侧 Nm，需按正常负载及机构允许接触扭矩选择；达到 M 时优先中止输出。
搜寻行程受 D 和 CAN 位置映射约束。异常时切换到中性输出并报错。电脑工具默认最多等待 150 秒。
普通单电机位置/速度、SZ 停止和 QZ 查询仍可用。六电机控制继续使用 Debug / Release。
单电机标定版允许用 `ZEROA` 将 1 号电机当前位置保存为驱动器零位。
烧录、自动找零参数和状态见 [1 号电机扭矩测试与机械寻零](docs/MOTOR1_HOMING.md)。

```bash
./scripts/flash.sh Debug
python3 -B tools/usb_motor.py --device /dev/ttyACM0
python3 -B tools/usb_motor.py --device /dev/ttyACM0 --command AL5V0.3BL5V0.3CL5V0.3DL5V0.3EL5V0.3FL5V0.3Z --seconds 3
```
