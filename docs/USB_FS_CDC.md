# USB 2.0 FS CDC 回显

`Debug` / `Release` 现在支持 [USB 双电机控制](USB_MOTOR_CONTROL.md)。本页回显操作须使用 `Echo` 固件。

`Echo` 固件通过原生 USB CDC 原样回显；USART1 配置和收发代码已移除。
USB 接收到的二进制字节按顺序原样返回，不增加换行，不解析电机命令。
本版跳过电机启动和 CAN 控制。`Debug` / `Release` 电机版不启用 USB 回显。

## CubeMX 与实际代码

硬件配置已写入 `DogH7.ioc`，此前已在工程副本中经 CubeMX 6.16 重新生成验证。
新增 USB 电机控制保持该配置，应用回调按 `DOGH7_ECHO_DEMO` 区分控制与回显。
应用回调写在 USER CODE 区域，独立缓冲模块由顶层 CMake 加入。
CubeMX 界面若此前已经打开此工程，请关闭旧视图后重新打开工程根目录的 `DogH7.ioc`，
以读取磁盘上的最新配置，避免旧视图保存时覆盖修改。

| 项目 | 当前值 |
| --- | --- |
| USB 外设 / 模式 | USB_OTG_FS / Device_Only，内置 PHY，Full Speed 12 Mbit/s |
| D− / D+ | PA11 / PA12 |
| USB_DEVICE 类 | CDC Virtual COM Port |
| USB 时钟 | 板载 HSE 25 MHz → PLL3 M=5 / N=96 / Q=10 → 48 MHz |
| CRS | 不启用；晶振方案不依赖 USB SOF 校准 |
| USB IRQ | OTG_FS_IRQn，优先级 5/0 |
| USB DMA / LPM / 低功耗 / SOF 引脚输出 | 关闭 |
| VBUS sensing | 关闭；PA9 不分配外设 |
| USB 描述符供电方式 | Self powered，沿用现有独立供电 |
| 主时钟 | 板载 HSE 25 MHz → PLL1 M=5 / N=160 / P=2 → CPU 400 MHz |
| AHB / APB | 200 MHz / 100 MHz |
| CAN FD 内核时钟 | PLL1Q，80 MHz |
| 最小堆 / 栈 | 0x2000 / 0x1000；实际使用的 `STM32H743XX_FLASH.ld` 已同步 |

按开发板原理图使用板载 25 MHz 晶振，USB 独立使用 PLL3Q 的 48 MHz。
CPU 保持 400 MHz，PLL1Q 保持 80 MHz，CAN 的工作频率保持原值。
USB 中间件和 PCD 的 LPM 标志统一关闭，并同步到 IOC。

### CPU 休眠时的 USB 时钟

主循环使用 `__WFI()` 等待中断。内置 FS PHY 需要在 CPU 休眠期间继续使用 USB 的
48 MHz 时钟；复位默认的 ULPI 休眠时钟设置会使本板 USB 枚举失败。
实机表现是 Linux 报 `device descriptor read/64, error -32`，板子收到 SETUP 请求字节，
却没有产生请求包完成事件。临时去掉 `__WFI()` 后可正常枚举。

在 `usbd_conf.c` 的 `USB_OTG_FS_MspInit 1` USER CODE 区域加入：

```c
__HAL_RCC_USB2_OTG_FS_CLK_SLEEP_ENABLE();
__HAL_RCC_USB2_OTG_FS_ULPI_CLK_SLEEP_DISABLE();
```

修复后保留 `__WFI()`，文本和 512 字节二进制回显均已实机通过。
这是独立于 USB Device 的 Low Power / LPM 选项的 RCC 设置；CubeMX 未提供本工程中的
对应生成项，因此放在其保留的 USER CODE 区域。重新生成代码时须启用 Keep User Code。

## 接口要求

已按用户提供的 `LXB743ZI-P1原理图.pdf`（第 1 页）核实板型为 LXB743ZI-P1：

| 板上连接 | 原理图网络 / MCU 引脚 |
| --- | --- |
| U11 Type-C D−，A7/B7 | USB0_N → PA11 |
| U11 Type-C D+，A6/B6 | USB0_P → PA12 |
| Type-C CC1 / CC2 | R12 / R13 各 5.1 kΩ 下拉 |
| MCU VDD33USB | 3.3 V，C30 1 µF 去耦 |
| Type-C VBUS | 板上 +5 V，未接 PA9 |
| U2 主晶振 | 25 MHz，PH0 / PH1 |

因此本板使用当前 `USB_OTG_FS` 配置，PA9 无需接 VBUS；PA9 / PA10 已释放。
板载 Type-C 直接连接 MCU，不包含硬件 USB 转串口芯片；运行 CDC 固件并成功枚举后
才会出现 `/dev/ttyACM*`。原理图备注也明确说明 Type-C 使用 PA11/PA12。

使用开发板上数据线直接连接 PA11/PA12 的原生 USB 数据口和数据线。
ST-Link、CH340 或只接电源的 USB 口不提供这条 CDC 通道。
USB PHY 的 VDD33USB 需按开发板原理图正常供电。

未连接 USB 时主循环继续运行；电机通信状态仍按原有逻辑处理。

## 编译、下载与测试

```bash
./scripts/flash.sh Echo
```

VS Code 请选择 `USB Echo with OpenOCD`，按 F5，运行 `build/Echo/DogH7.elf`。
`Debug with OpenOCD` 已改为 USB 电机控制，不用于原样回显。
连接正确且枚举成功后，Linux 通常会出现 `/dev/ttyACM0`，USB ID 为 `0483:5740`。
设备编号可能变化，以系统实际识别结果为准。

串口助手选择这个 CDC 端口，关闭本地回显，发送 `hello USB FS`，应收到相同内容。
115200 等波特率设置只是 CDC line coding，不限制原生 USB 的线路速率。

也可使用仅依赖 Python 标准库的工具：

```bash
python3 -B tools/usb_echo.py --device /dev/ttyACM0 --text 'hello USB FS'
python3 -B tools/usb_echo.py --device /dev/ttyACM0 --benchmark --seconds 30 --output measurements/usb-fs-new.json
```

工具先校验文本和包含 00/FF 的 512 字节二进制回显，然后测 32/128/512 字节 RTT 和有效吞吐。
测量口径沿用串口/UDP 测试：电脑应用层往返，包含系统和 USB 开销；有效载荷只计一次。
USB 是字节流，一个写操作可以分多次读取，应用协议后续应自行处理帧边界。

## 缓冲与诊断

USB OUT 回调把数据放入 16 KiB 环形缓冲，IN 每次提交至多 1024 字节。
发送区域一直保留到 USB 栈报告发送完成（包含需要的零长度包），防止重用接收缓冲时破坏回显。
缓冲空间不足时暂停重装 OUT，通过 USB NAK 让主机重试；腾出空间后继续接收。
因此主机在暂停读取时可能发送变慢或等待，这是流控行为。
收发完成中断直接推进回显，主循环只负责重试，不按每毫秒一包限速。
USB 复位、取消配置和重新配置时清理旧连接的未完成数据。

`usb_echo_diagnostics` 可查看：

- `configure_count` / `deconfigure_count`：CDC 配置、取消配置次数。
- `received_packets` / `received_bytes` / `transmitted_bytes`：OUT 包、接收字节及完成回显字节。
- `backpressure_count`：缓冲不足导致暂停接收的次数。
- `aborted_bytes`：USB 重置或取消配置时尚未完成回显的字节数。
- `api_error_count`：USB API 异常或回调约束错误次数。
- `max_queued_bytes` / `queued_bytes` / `configured`：最高/当前排队量以及 CDC 是否配置。

主机测试已覆盖二进制流、延迟 IN 完成、缓冲满后 NAK、256 KiB 连续流与环形回绕、
控制请求、临时忙重试和 USB 重配置。实机结果以电脑成功枚举并完成回显为准。

## 2026-11-09 USB 实测记录

本节速率和延迟对应移除 W5500 前的 Echo 固件，作为历史实测数据保留。
当前工程已移除 W5500、SPI1、UDP 及 USART1；本节数据仅描述当时的固件。

最终 `Echo` 固件已通过 ST-Link 烧录及校验，电脑识别为 `0483:5740`，端口为
`/dev/ttyACM0`。以下测量期间 CPU 正常执行 `__WFI()`，没有调试暂停。
先验证中文文本及含全部字节值的 512 字节二进制回显，再测延迟和连续传输。

| 每次有效载荷 / B | 样本数 | 平均 RTT / ms | P99 / ms | 最大 / ms | 内容错误 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 32 | 1000 | 0.130 | 0.196 | 0.240 | 0 |
| 128 | 1000 | 0.346 | 0.430 | 0.469 | 0 |
| 512 | 1000 | 1.132 | 1.404 | 1.491 | 0 |

连续发送 30 秒，电脑每次写入至多 512 字节，在途窗口 4096 字节：

- 逐字节校验通过 **17,050,215 B**；含收完在途数据，实际用时 30.004 秒。
- 有效吞吐 **568.27 kB/s（4.546 Mbit/s）**，内容错误和传输超时为 0。
- 全部测试（含预热）的主机载荷总量为 **17,736,192 B**，与板上接收及完成回显计数完全一致。
- 板上 `api_error_count`、`aborted_bytes`、`backpressure_count` 均为 0，结束时排队字节为 0。

这里的吞吐只计一份回显载荷；USB 总线同时承载发出和返回的流量。
**12 Mbit/s 是 FS 线路速率，不是当前双向回显的应用吞吐。**
RTT 为电脑应用层完整往返时间，包含 Linux 调度和 USB 开销；没有独立测量单程延迟，
也未加入电机控制及 CAN 调度，不能将本次结果视为完整控制周期或最高带宽保证。

随后通过 ST-Link 连续进行 3 次 MCU 复位，全部重新枚举并通过文本和二进制回显。
复位开始到成功回显约为 2.75 / 1.00 / 1.00 秒，包含测试程序等待、启动及一次旧端口超时。
第一次复位期间旧 `/dev/ttyACM0` 尚未退出，重开新枚举的 `/dev/ttyACM1` 后通过；
后两次使用 `/dev/ttyACM0`。因此复位或重新烧录后，需要关闭旧连接并按实际编号重开串口助手。
这 3 次是 MCU 复位测试，未执行断电循环测试。

与之前独立测量的 115200 串口及 UDP 相比，32 字节平均 RTT 分别约为
3.04 / 0.99 / 0.13 ms（串口 / UDP / USB）。512 字节时 USB 平均 RTT 约 1.13 ms，
UDP 约 0.99 ms；不能把小包延迟优势推广到全部长度。
此前串口、UDP 的 30 秒有效吞吐分别为 11.54 / 512.77 kB/s，见
[之前的串口与 UDP 测量说明](LINK_BENCHMARK_2026-11-09.md)。这些为分开测试的结果。

- [本次完整 RTT 样本与吞吐](../measurements/usb-fs-2026-11-09.json)
- [固件 SHA-256、板上计数与复位记录](../measurements/usb-fs-2026-11-09-metadata.json)
- [连续测试后的 ST-Link 读数](../measurements/usb-fs-2026-11-09-diagnostics.txt)

`DogH7.ioc`、`main.c`、`usbd_conf.c`、`usbd_cdc_if.c` 已在工程副本中再次经 CubeMX
6.16 重新生成并逐文件比较，内容一致。Echo / Debug / Release 均编译通过。
上述测试对应当时的 `Echo` 固件。

## 历史：移除 W5500 后的检查（2026-11-09）

以下内容记录当时保留 USART1 的版本；当前配置见下一节。

`DogH7.ioc` 不再启用 SPI1，也不配置原 W5500 的 PA5 / PA6 / PA7、PB0 / PB1。
USART1 的 PA9 / PA10、USB FS 的 PA11 / PA12，以及 CAN FD 的 PD0 / PD1 保留。
HSE 25 MHz、CPU 400 MHz、PLL1Q 80 MHz 和 USB PLL3Q 48 MHz 保持原值，
USB 的 CPU 休眠时钟修复仍在 `usbd_conf.c` 的 USER CODE 区域。

CMake 回显开关已改为 `DOGH7_ECHO_DEMO`，`Echo` preset 开启，`Debug` / `Release` 关闭。
VS Code 当前仅 `USB Echo with OpenOCD` 使用 Echo 固件；默认 Debug 入口为 USB 电机控制。
USB 回显与串口回显互相独立；每条通道的数据只返回到原通道。

本次移除后的检查结果：

- 已在工程副本中实际运行 CubeMX 重新生成；IOC、main、GPIO、USART1、FDCAN、HAL 配置、
  USB MSP 与 CDC 回调逐文件比较一致，USB 休眠时钟修复保留。
- Echo / Debug / Release 均编译通过，没有编译警告；三个配置都不再编译 SPI 或网络驱动。
- 电机方向/减速比/限位/反馈换算测试，以及 USB 缓冲和重配置主机测试通过。
- 新 Echo 固件已烧录并校验。USB 实机通过中文文本和 512 字节二进制回显，
  随后连续传输 5 秒，2,851,300 字节全部校验通过，内容错误和超时为 0。
- 本轮重新枚举为 `/dev/ttyACM1`；稳定设备链接为
  `/dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_316D345A3232-if00`。
- 本轮电脑未识别到 CH340/USART1 转接器；USART1 配置、收发实现和中断入口已保留并完成编译核对，
  本轮未重新进行物理串口收发测量。

原始 USB 检查记录见 [移除 W5500 后的 USB 实测](../measurements/usb-without-w5500-2026-11-09.json)。

## 当前 CubeMX 配置：仅 USB 通信

`DogH7.ioc` 已移除 USART1 Asynchronous、USART1_IRQn 和 PA9 / PA10 的引脚分配。
`usart.c/.h`、`serial_echo_demo.c/.h`、串口启动诊断和应用中断处理已删除，
HAL UART 模块关闭，CMake 不再编译 UART 驱动。
USB CDC 使用的 Linux 虚拟串口仍会显示为 `/dev/ttyACM*`，这属于原生 USB 通信。

保留 USB FS PA11 / PA12、CAN FD PD0 / PD1 和 SWD PA13 / PA14。
USB 的 48 MHz 时钟、CPU 休眠时钟修复、收发缓冲和电机控制周期保持原值。
`Debug` / `Release` 为 USB 双电机控制；`Echo` 仅做 USB 回显。
VS Code 的回显入口改为 `USB Echo with OpenOCD`。

已在工程副本中用 CubeMX 6.16 重新生成并比较，USB 回调和电机 USER CODE 保留。
若 CubeMX 已经打开旧工程，请关闭后重新打开根目录的 `DogH7.ioc`，再进行配置或生成。
