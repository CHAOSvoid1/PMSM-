# DM-MC-Board01 V2.0｜DM6248 控制固件

这份说明适用于完成版的 STM32C593RET6 工程。Simulink 模型、控制公式、上位机脚本和结果解读见[项目 README](../README.md)。

## 接线与实验入口

| 接口 | 实际配置 | 怎么接 |
| --- | --- | --- |
| 电机 | DM-J6248P-2EC，24 V 版 | 24 V 供电，固定电机，给输出轴留足一整圈行程。 |
| CAN1 | PB9 为 MCU TX，PB8 为 MCU RX | 通过开发板 CAN 收发器的 CANH／CANL 接电机对应端子。PB8/PB9 是 MCU 侧信号。 |
| USART1 | PA9 为板端 TX，PA10 为板端 RX，115200 baud、8N1 | 无线串口的 RX 接 PA9，TX 接 PA10，并共地。用设备管理器确认电脑侧 COM 号。 |
| 烧录 | 无线 DAPLink，CMSIS-DAP v2，SWD | 使用完成版 OpenOCD 配置，编译与烧录步骤见下文。 |

上电后从项目根目录运行 run_dm6248("COM7")，按本机端口替换 COM7。正常演示依次运行 PID 和超螺旋，各 15 s。脚本先发送 STOP，检查电机失能、CAN 回传在更新且速度接近零，再下发 DEMO_V2_PID 和 DEMO_V2_SMC。运行中由独立串口进程发送 PING。板端约 500 ms 无心跳会失能，演示速度保护为 3 rad/s，相对启动角的位置保护为 2π＋0.5 rad。脚本报停机时先看当轮的 UART 和采集进程日志。停机码 4 对应主机心跳超时。

## 工程入口与文件位置

| 路径 | 用途 |
| --- | --- |
| CMakeLists.txt / CMakePresets.json | CMake ≥ 3.30，Ninja 生成器。配置与构建预设均为 debug_GCC_STM32C593RET6，目标是 DM_MC01_V2。 |
| cmake/GCC.14.3.1.cmake | GNU Arm GCC 工具链配置。 |
| cmake/user/Application.cmake | 将 User_Files 下的 C/C++ 应用源码加入目标，也是项目自定义构建设置的入口。 |
| generated/hal | 外设初始化，包括 FDCAN1、USART1。 |
| User_Files/3_Motor/DM6248 | 力矩 PID、滑模、参考轨迹、MIT 打包、板端保护和日志。 |
| openocd | stm32c5_dap.cfg 和 STM32C5 Flash Loader。 |
| build/debug_GCC_STM32C593RET6 | 预设的构建产物目录，烧录选此处的 DM_MC01_V2.elf。 |

## 首次编译和烧录

### 编译

用 CLion 打开本 `firmware` 目录。配置环境需能找到 GNU Arm GCC、Ninja 和 CMake（3.30 或更新版本）。选择配置与构建预设 **debug_GCC_STM32C593RET6**，编译目标 **DM_MC01_V2**。

也可以把上述工具加入本机 PATH，从 `firmware` 目录打开 PowerShell：

~~~powershell
cmake --preset debug_GCC_STM32C593RET6
if ($LASTEXITCODE -ne 0) { throw 'CMake configure failed' }
cmake --build --preset debug_GCC_STM32C593RET6
~~~

若 GCC 报 **Cannot create temporary file**，将当前 PowerShell 会话的 `TMP` 和 `TEMP` 指向本机一个已存在、可写且只含 ASCII 字符的目录，然后重试。

### 烧录与校验

使用支持 STM32C5 的 OpenOCD，将 `openocd` 加入本机 PATH。无线 DAPLink 使用 CMSIS-DAP v2 和 SWD。CLion 的烧录配置使用项目内的 `openocd/stm32c5_dap.cfg` 和编译生成的 `build/debug_GCC_STM32C593RET6/DM_MC01_V2.elf`。

也可在 `firmware` 目录用 PowerShell 烧录：

~~~powershell
$elf = (Resolve-Path -LiteralPath './build/debug_GCC_STM32C593RET6/DM_MC01_V2.elf' -ErrorAction Stop).Path.Replace('\','/')
openocd -f './openocd/stm32c5_dap.cfg' -c "program {$elf} verify reset exit"
~~~

出现 **Verified OK** 表示烧录校验通过。若 OpenOCD 找不到 `interface/cmsis-dap.cfg` 或 `target/stm32c5x.cfg`，用 `-s` 指定本机 OpenOCD 安装中的 `scripts` 目录。工程配置会从同目录加载 C5 Flash Loader。如果手动复制带方括号的 Loader 文件，PowerShell 使用 `Copy-Item -LiteralPath`。
