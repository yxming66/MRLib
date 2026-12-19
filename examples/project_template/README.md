# 可复制的项目接入文件（H723 / FreeRTOS）

这是普通 C/C++ 示例文件，复制后归项目维护，不涉及生成器。以 engineering_hero 的底盘板为基线；不是完整 Cube 工程，不提供启动文件、HAL 和链接脚本。先用自己的 .ioc 生成并编译通过 Cube 工程。

## 文件选择与修改位置

| 文件 | 用途 | 新项目要改什么 |
| --- | --- | --- |
| board/fdcan_endpoints.c/.h | CAN 句柄、过滤器、共享 RAM 检查 | 实际启用的控制器、FIFO、过滤器数量和 RAM 规划 |
| board/time_source.c/.h | 微秒时间源及更新钩子 | 定时器、APB 时钟与 Cube HAL 时基；本例为 TIM23 |
| board/uart_endpoints.c/.h | UART 命名登记 | huart 句柄与名称，波特率在 Cube 改 |
| board/gpio_endpoints.c/.h | GPIO/EXTI 命名登记 | main.h 引脚宏和输入/输出/EXTI 模式 |
| board/spi_endpoints.c/.h | SPI 命名登记 | 总线句柄，Cube 配置须满足 BSP_SPI 契约 |
| board/pwm_endpoints.c/.h | PWM 命名登记 | 定时器、通道、真实内核时钟、位宽与共享关系 |
| board/bindings.hpp | 项目功能使用哪个物理端点 | 名称必须匹配对应登记表 |
| app/robot_config.hpp | 几何、ID、周期、超时、方向等参数 | 按实际机器人填写；示例值不是通用默认值 |
| app/chassis_assembly.hpp | 静态创建电机、轮组和底盘对象 | 电机型号、轮数、控制配置 |
| app/chassis_task.cpp/.hpp | 通过 PeriodicTask 创建静态线程，提供 Init/Step/Fault | 任务周期、优先级和业务 |
| app/gimbal_task.cpp/.hpp | yaw-pit 双轴云台周期任务示例 | yaw/pitch 电机、IMU/命令/状态适配 |
| app/remote_control_task.cpp/.hpp | DR16 阻塞接收及受保护的最新快照 | UART/DMA、遥控端点和任务启动 |
| app/cmd_center.cpp/.hpp | 输入有效性、模式回调、多来源路由及仲裁 | 选源策略、命令映射、NUC 快照绑定和模块输出 |
| app/imu_task.cpp/.hpp | 可选的 BMI088 采集、静止校准和姿态估计任务 | SPI/GPIO 端点、安装坐标、陀螺仪偏置，见 [IMU 接入](app/imu_task.md) |
| app/shoot.cpp/.hpp | 可选的摩擦轮与拨弹机构控制任务 | CAN 端点、电机 ID/方向、PID 和热量参数，见 [射击任务](app/shoot.md) |
| app/app_messages.hpp | 本板任务通信数据结构 | 命令和反馈内容 |
| app/app_init.cpp/.h | 初始化线程入口与创建业务任务 | 本板要启动的任务 |
| cmake/mr_sources.cmake | 显式源码和库 target 清单 | 相对库路径、选用的外设和功能 |

每块板拥有自己的 app、board、Cube 工程和构建目标。`cmake/mr_sources.cmake` 是本例唯一的源码选择清单；在 CMake 配置时设置下列开关，源码、宏和启动入口随之改变。`robot_config.hpp` 只负责对应功能的参数。全部关闭时会运行命令仲裁和四轮反馈观察，不发送底盘控制帧。

| 开关（默认 OFF） | 硬件 | 启用后仍需项目提供 |
| --- | --- | --- |
| `MR_EXAMPLE_ENABLE_DR16` | UART5 RX DMA | 遥控信号，按本车定义授权与拨杆映射 |
| `MR_EXAMPLE_ENABLE_IMU` | SPI2、GPIO/EXTI、DMA | 安装旋转、偏置校准、传感器就绪中断 |
| `MR_EXAMPLE_ENABLE_GIMBAL` | FDCAN2 FIFO0，两台 DM4310 | 带时间戳的命令与底座航向，见[接入说明](app/gimbal_task.md) |
| `MR_EXAMPLE_ENABLE_SHOOT` | FDCAN3 FIFO1，独立 RM 总线 | `SubmitCommand` 授权及对应反馈，见[接入说明](app/shoot.md) |

## 复制与构建接入

建议结构：

```text
robot_project/
  libraries/MRLib/
  firmware/chassis_board/
    Core/ Drivers/ Middlewares/     # Cube 生成
    app/                           # 复制本例 app
    board/                         # 复制本例 board，按开关编译
    cmake/mr_sources.cmake          # 复制本例 cmake 文件
    CMakeLists.txt
```

本板 CMakeLists.txt 启用 CXX、C++17，在 add_subdirectory(cmake/stm32cubemx) 后加入：

```cmake
include(cmake/mr_sources.cmake)
```

这段清单用于新工程。已有工程已手写相同目标时，选一种写法保留，避免重复定义目标、重复编译 BSP。不要递归扫描编译 examples 或整个 User。Cube 生成的链接语句通常是 plain 写法，本例保持一致。

## main.c 需要添加的内容

把 [board/memory.ld.inc](board/memory.ld.inc) 内容放入主链接脚本的 `SECTIONS` 内，替换已有同名段，勿重复定义。要求 `MEMORY` 有本板的 RAM_D1 和 RAM_D2。`.mr_task_stack` 只放由 RTOS 初始化的裸栈数组；`.dma_buffer` 只放 DMA 暂存区。两者均为 NOLOAD，不可放依赖启动初始化的对象。本例的 DMA 策略只接受 D-Cache 关闭且位于 D2 的缓冲区；板上开启缓存时须按 MPU/缓存策略替换 `board/dma_policy.c`。检查 `.map`，两个 32 字节 DMA 缓冲区应位于 `0x30000000..0x30007fff`，不应落在 DTCM。

在 USER CODE Includes 中引入 `board/time_source.h`、`board/endpoints.h`。

在 SystemClock_Config 与 SystemPower_Config 之后、使用库计时之前（本例 USER CODE SysInit）：

```c
if (!Board_TimeInit()) Error_Handler();
```

在全部 MX_*_Init 完成后、osKernelInitialize 之前（USER CODE 2）：

```c
if (!Board_RegisterEndpoints()) Error_Handler();
```

该入口统一登记 CAN 和已选外设、安装 DMA 策略。不要再单独重复登记。端点配置和内存布局必须先通过检查。默认 FDCAN1 接收标准帧、FDCAN3 接收标准/扩展帧，云台开启时再登记 FDCAN2 标准帧。三路都要核对 Cube 的共享 RAM 区间。

在现有 HAL_TIM_PeriodElapsedCallback 的 USER CODE Callback 0 加入：

```c
Board_TimeOnUpdate(htim);
```

保留 Cube 原有对 HAL_IncTick() 的调用且只能调用一次。不要再定义第二个同名 HAL 回调。TIM23 是本例 Cube 已启动的 HAL 时基，1 MHz 计数、ARR=999、APB2 /2；其他板子必须调整源码的校验和计时实现。更新中断优先级为 0，不能调用 FreeRTOS API；最大屏蔽/延迟应小于 1 ms，不适用于暂停该定时器的低功耗流程。

## 任务如何启动

在 Cube freertos.c 的 USER CODE Includes 引入 app/app_init.h，在 MX_FREERTOS_Init 的 USER CODE RTOS_THREADS 中加入：

```c
if (!App_CreateInitTask()) Error_Handler();
```

`Task_Init` 在调度器启动后调用一次 `BSP_FDCAN_Init`，分别创建已选任务。`g_app.created_mask`、`failed_mask` 和 `blocked_mask` 区分创建成功、创建失败和依赖缺失，位定义见 `app_init.h`。CAN 初始化失败时遥控和 IMU 仍会尝试创建。创建成功后再看各任务的心跳、有效性和设备状态，不能仅凭 `APP_TASKS_CREATED` 判断已经闭环。

App_CreateInitTask 只调用一次；BSP_FDCAN_Init 必须等 RTOS 正在运行后调用。其他设备的回调和收发启动放在初始化线程或其所属任务中，启动后不要重新登记端点。

## UART、GPIO、SPI、PWM 怎么用

登记表只连接硬件和名称，不会自动开始串口收发、启动 PWM 或改变电源输出。

```cpp
#include "board/bindings.hpp"
#include "bsp/uart.h"
#include "bsp/gpio.h"
#include "bsp/pwm.h"

// 设备初始化时取得端点，先检查端点是否有效。
auto uart = BSP_UART_FindEndpoint(board::bindings::kTelemetryUart);
auto cs = BSP_GPIO_FindEndpoint(board::bindings::kAccelCs);
auto buzzer = BSP_PWM_FindEndpoint(board::bindings::kBuzzerPwm);
```

UART：登记后安装回调，再调用 BSP_UART_ReceiveToIdle 或 Transmit。false 表示中断异步模式，true 表示 DMA；缓冲区必须一直有效到完成回调。设备驱动使用 Claim 和 Owned 回调避免抢占串口。BSP 提供 HAL UART 回调入口，不要在项目中重复定义。推荐 ReceiveToIdle + RxEvent 回调，保留 Cube 的 HAL_UART_IRQHandler 即可，不调用 BSP_UART_IRQHandler（它会提前清除 IDLE 标志）。只有使用旧 IDLE_LINE 回调模式时才添加该 IRQ 钩子，并自行启用 IDLE 中断；同一串口不能混用两种 IDLE 处理方式。

GPIO：BSP_GPIO_WritePin 设置输出；EXTI 必须先 RegisterCallback 再 EnableIRQ。边沿、路由、共享 NVIC 和 HAL_GPIO_EXTI_IRQHandler 仍由 Cube 生成和配置，回调在中断执行。

SPI：本例只登记 SPI2，支持 8 位主机、双线、无 CRC。一个总线由一个任务管理，或项目自己加锁；片选及连续传输由项目/设备管理。SPI 的异步缓冲区同样要保持有效到完成。

PWM：显式 SetComp/SetPulseUs 后才 Start。共享定时器的多个通道使用相同频率，本例全部禁止独立改频，避免影响其他通道；专用定时器才可在登记表允许 SetFreq。

每次调用都检查 BSP_OK/错误返回值。UART/SPI 要同时编译 User/bsp/dma.c，即使先只用中断模式。H7 使用 DMA 前还必须由 board 安装 BSP_DMA_Configure 的校验/缓存同步钩子；没有钩子会拒绝 DMA。钩子须确认 DMA 可访问内存（不能直接使用 DTCM）、对齐和 D-cache 一致性，见 User/bsp/dma.h 的契约。本例策略仅适用于上述 H723 内存布局。

## DR16 遥控器任务

DR16 驱动等待 UART/DMA 完成事件，不能放进 1～2 ms 的 `PeriodicTask`。按 [遥控器任务说明](app/remote_control_task.md) 完成 UART、DMA 内存/Cache 接入后，配置 `-DMR_EXAMPLE_ENABLE_DR16=ON`，CMake 会添加接收源码并启动任务。默认 OFF 时无遥控输入，命令保持禁用。

接收任务保存 `RemoteInput` 最新快照，CmdCenter 统一检查有效性、调用模式选择回调、生成候选并仲裁。右拨杆中档选遥控，下档选 NUC，上档/未知停止；左拨杆先上档布防，再中/下档使能。NUC 接收协议留给项目，通过 read_nuc 回调接入，未绑定/超时不会退回手动。逐块阅读和扩展方式见 [CmdCenter 示例](app/cmd_center.md)。

## 板载 IMU

板载 BMI088 使用独立采集任务。配置 `-DMR_EXAMPLE_ENABLE_IMU=ON` 前，按 [IMU 接入说明](app/imu_task.md) 配置 SPI2、数据就绪中断和 DMA。IMU 源文件定义 `MRLIB_APP_IMU_TASK`，对应校准、坐标变换和任务参数由 `robot_config.hpp` 启用。

## 当前底盘示例的范围

麦克纳姆、4 个 M3508、0x201～0x204 顺序为右前/左前/左后/右后；轮径 0.18 m、前后中心距 0.60 m、左右中心距 0.50 m，额外减速比 1。M3508 自带减速比已在库中处理。

示例完成命令映射/切源并采集反馈，control_enabled 保持 false，不发送电机控制帧。其他任务通过 `ReadChassisStatus` 读取同周期命令、命令中心诊断和反馈。方向确认、PID/执行器限幅、故障停机和控制输出仍须由项目完成。台阶字段仅演示多模式映射，没有对应机构装配。CAN 表基于当前 .ioc：Cube 初始化 FDCAN1/2/3（均参与 RAM 检查），库登记 FDCAN1 与 FDCAN3；换板须同步修改。

新增模块时，增加该模块的装配/任务/消息和 CMake 依赖即可，不必新增模板生成器。维护者仅在公共接口变化时同步更新这些示例；复制出去的项目按自己的版本维护，不自动覆盖。

## 本次验证

CmdCenter 提供独立主机测试入口，直接编译本例 cmd_center.cpp：

```sh
cmake -S examples/project_template/tests -B build/cmd-center-example -G Ninja
cmake --build build/cmd-center-example
ctest --test-dir build/cmd-center-example --output-on-failure
```

2026-11-18：四组主机测试通过；使用 engineering_hero 的 H723 HAL/FreeRTOS 头文件和 ARM GCC 对 5 个 app C++、6 个 board C 实现进行严格语法编译检查（-Wall -Wextra -Wpedantic -Werror）。模板 CMake 在独立临时消费工程中以 DR16 OFF/ON 两种配置编译为静态库，验证源码清单和依赖。未执行完整固件链接、烧录或板上验证；复制到新板仍需完成这些验收。

## PeriodicTask 底盘任务

chassis_task.cpp 使用 ChassisApplication::Init/Step/Fault；CreateChassisTask 将对象和三个无捕获 lambda 交给 PeriodicTask。Init 注册反馈和 CmdCenter，Step 每周期更新命令和反馈，使用 osDelayUntil 等待。超时、初始化/业务失败或等待失败时执行 Fault 后退出线程。当前无电机发送；接入闭环前须在 Fault 实现停止输出策略。

## Yaw-pit 云台任务

`MR_EXAMPLE_ENABLE_GIMBAL=ON` 同时加入 `gimbal_assembly.cpp` 和 `gimbal_task.cpp`，链接 `mr::module_gimbal`。见[双轴示例](app/gimbal_task.md)。

## 射击任务

`MR_EXAMPLE_ENABLE_SHOOT=ON` 会加入射击控制任务并在 `Task_Init` 中创建它。任务源文件通过 `MRLIB_APP_SHOOT_TASK` 启用 `robot_config.hpp` 中的射击参数。板上须登记相应 CAN 端点，并按实际摩擦轮、拨弹电机和机械结构校验 ID、方向及控制参数；该示例初值不可直接视为已调试参数。参见 [射击任务接入说明](app/shoot.md)。
