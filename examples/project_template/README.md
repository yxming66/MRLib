# 可复制的新板 app / board / CMake 模板（STM32H7 / FreeRTOS）

本目录把 `engineering_hero` 与 `general_infantry` 中重复的板级接入方式整理为可复制示例：任务入口、DR16、IMU、底盘、云台、射击、BSP 端点登记和 CMake 源码选择。它不是完整 CubeMX 工程，不包含启动文件、HAL、FreeRTOS、链接脚本或机器人特有的控制行为。

模板以 STM32H723、FreeRTOS、CubeMX 生成句柄为起点。两个项目都使用 H7，因此复用价值最高的是 app 生命周期、BSP 绑定、DMA 内存约束和 CMake 结构。换 MCU 或时钟树时，必须重新检查 `board/time_source.c`、`board/dma_policy.c`、`board/memory.ld.inc` 和 FDCAN RAM 检查。

## 文件怎么选

| 文件 | 内容 | 新板要改什么 |
| --- | --- | --- |
| `CMakeLists.txt` | 固件目标、语言标准、CubeMX 子目录入口 | 项目名、toolchain 和 CubeMX 目录 |
| `cmake/mr_sources.cmake` | 功能开关、app/board 源码、MRLib target 和设备源码清单 | 按功能打开选项；新模块在这里登记 |
| `app/app_init.cpp/.h` | 运行时创建选中任务并记录创建诊断 | 新任务的创建入口与诊断位 |
| `app/robot_config.hpp` | 底盘、遥控、IMU、云台、射击及辅助机构参数 | 电机 ID、方向、周期、几何、PID、限位、坐标变换 |
| `app/app_messages.hpp` | app 任务之间交换的数据结构 | 本板命令和状态字段 |
| `app/chassis_*`、`cmd_center.*` | CmdCenter 和只读底盘反馈任务示例 | 按本车模式映射和底盘机构修改；控制输出需项目自行接入 |
| `app/gimbal_task.*`、`gimbal_assembly.cpp` | 两轴 yaw-pitch DM 电机任务示例 | 端点、ID、方向、增益、限位和命令来源 |
| `app/remote_control_task.*` | DR16 阻塞接收任务和最新快照 | UART、DMA、超时参数 |
| `app/imu_task.*` | BMI088 采集、校准、坐标变换和姿态估计 | SPI、片选、数据就绪、安装方向和偏置 |
| `app/shoot.*` | 摩擦轮与拨弹机构任务示例 | CAN、电机 ID、方向、PID 和热量参数 |
| `board/board_config.h` | CubeMX 句柄是否存在、端点名称、FDCAN FIFO/过滤器和 IMU GPIO 名 | 按本板实际生成的 `fdcan.h`、`usart.h`、`spi.h`、`main.h` 修改 |
| `board/bindings.hpp` | app 用途绑定到已登记的端点名称 | 名称必须和 `board_config.h` 中的端点名一致 |
| `board/*_endpoints.c/.h` | 把 HAL 句柄登记给 MRLib BSP | 只有增加或改变外设时才调整登记表 |
| `board/time_source.*` | TIM23 微秒时基及 HAL tick 更新钩子 | 定时器、时钟分频和 IRQ；不是跨板通用值 |
| `board/dma_policy.*`、`board/memory.ld.inc` | DMA 缓冲区地址校验、任务栈和 DMA 链接段 | 按芯片 RAM 区域、D-Cache/MPU 策略调整 |

`robot_config.hpp` 中已包含工程车和步兵项目常见的参数类型：麦轮几何、履带与升降机构、两轴和三轴云台、M2006 位置/速度 PID、IMU 算法与坐标旋转、射击参数。三轴云台及辅助电机区块是参数参考，需要对应 app assembly/task 才会生效；当前模板的 `gimbal_task.cpp` 只实现两轴 yaw-pitch 示例。

## 选择要编译的 app

`cmake/mr_sources.cmake` 中的选项统一控制 app 源码、BSP 驱动、端点登记、MRLib target 和 `Task_Init` 创建入口。全部默认关闭，按新板需求打开：

| CMake 选项 | 编译内容 | 还要准备 |
| --- | --- | --- |
| `MR_EXAMPLE_ENABLE_CHASSIS` | CmdCenter、底盘反馈任务、`mr::module_chassis`、FDCAN | 命令映射、反馈 ID、轮型及几何 |
| `MR_EXAMPLE_ENABLE_DR16` | DR16 任务、UART、DMA、`device/dr16.c` | 在 `board_config.h` 选择 UART，并在 CubeMX 配好波特率、RX DMA 和 IRQ |
| `MR_EXAMPLE_ENABLE_UART_ENDPOINTS` | UART BSP 和端点登记，不启动业务协议 | 自己的 NUC/遥测协议任务和 UART 端点 |
| `MR_EXAMPLE_ENABLE_IMU` | BMI088 任务、SPI/GPIO、DMA、`device/bmi088.c`、`mr::module_attitude` | SPI、CS、EXTI/DMA 和传感器安装参数 |
| `MR_EXAMPLE_ENABLE_SPI_ENDPOINTS` | SPI BSP 和端点登记，不创建 IMU 任务 | 自己的 SPI 设备驱动与片选 GPIO |
| `MR_EXAMPLE_ENABLE_GPIO_ENDPOINTS` | GPIO BSP 和示例 IMU GPIO 登记 | 按需改写 `gpio_endpoints.c` 适配其他 GPIO 用途 |
| `MR_EXAMPLE_ENABLE_GIMBAL` | 两轴 yaw-pitch DM 任务和 `mr::module_gimbal` | FDCAN 端点、命令和底座 yaw 来源 |
| `MR_EXAMPLE_ENABLE_SHOOT` | 射击任务和 `mr::module_shoot` | FDCAN 端点、射击授权与热量数据 |
| `MR_EXAMPLE_ENABLE_PWM_ENDPOINTS` | H723 PWM BSP 和示例 PWM 登记表 | 定时器时钟、通道及共享定时器关系 |

若 UART/SPI 仅用于项目自己的协议或设备，打开对应 `*_ENDPOINTS` 选项，并把业务任务加入 `APP_SOURCES` 和 `Task_Init`；外设登记本身不会自动产生协议收发。

例如，若新板需要 DR16、IMU 和步兵式射击任务，可在 CMake 配置参数中添加：

```text
-DMR_EXAMPLE_ENABLE_DR16=ON
-DMR_EXAMPLE_ENABLE_IMU=ON
-DMR_EXAMPLE_ENABLE_SHOOT=ON
```

要构建工程车底盘观察例程，可添加 `-DMR_EXAMPLE_ENABLE_CHASSIS=ON`。若使用工程车特有的机械臂、三轴云台、NUC 协议或定制控制模式，把对应 app 源码加入 `APP_SOURCES`，将其所用库 target 加入 `MR_TARGETS`，并在 `Task_Init` 中创建；不要只打开不匹配的示例任务。

每个固件板仍应有独立的 `app/`、`board/`、CubeMX 工程和 CMake 构建目标。不要递归扫描整个 `MRLib/User` 或 `examples`，以免重复编译库源码。

## 复制到新项目

建议先生成并独立构建 CubeMX 工程，再复制模板：

```text
robot_project/
  libraries/MRLib/                 # MRLib 子模块
  firmware/new_board/
    Core/ Drivers/ Middlewares/     # CubeMX 生成
    cmake/stm32cubemx/              # CubeMX 生成
    app/                            # 复制 examples/project_template/app
    board/                          # 复制 examples/project_template/board
    cmake/mr_sources.cmake          # 复制模板中的文件
    CMakeLists.txt                  # 复制模板中的文件
```

在 `CMakeLists.txt` 里改 `CMAKE_PROJECT_NAME`，确认 toolchain 和 CubeMX 目录，再配置功能开关。`MR_LIBRARY_ROOT` 默认按 `firmware/<board>/../../libraries/MRLib` 计算；目录不同就通过 CMake cache 参数指定实际路径。

然后按这个顺序修改：

1. 在 CubeMX 配好本板实际外设和引脚，并确认 Cube 生成代码可独立编译。
2. 修改 `board/board_config.h`：关闭本板不存在的 FDCAN/UART/SPI 句柄，核对端点名称、CAN RX FIFO 和过滤器数量，更新 BMI088 的 GPIO 名。物理引脚复用、速率、DMA stream、NVIC、UART 波特率、SPI 模式仍由 CubeMX `.ioc` 管理。
3. 修改 `board/bindings.hpp`，让 `kChassisCan`、`kGimbalCan`、`kRemoteUart`、`kImuSpi` 等用途绑定到已登记名称。
4. 修改 `app/robot_config.hpp` 中被选模块的参数；删掉不使用的辅助参数区块，避免误以为示例值已完成整定。
5. 修改 `app/app_init.cpp` 或 `cmake/mr_sources.cmake`，加入项目自己的任务、消息和库依赖。
6. 把 `main.c` 中的时基、端点登记、任务入口钩子接好（下文有代码）。

## CubeMX 生成代码要接的钩子

把 [board/memory.ld.inc](board/memory.ld.inc) 中的段放入主链接脚本 `SECTIONS`，替换已有同名段，不要重复定义。链接脚本 `MEMORY` 必须定义与本板地址对应的 `RAM_D1` 和 `RAM_D2`。`.mr_task_stack` 放静态 FreeRTOS 原始栈；`.dma_buffer` 放 DMA 暂存区。不要把依赖启动初始化的 C++ 对象放进 `NOLOAD` 段。模板的 DMA 策略假定 H723 D-Cache 关闭且 DMA 缓冲区在 RAM_D2；启用 Cache 或换 MCU 时要按 MPU/Cache 和芯片 DMA 可达内存重写。

在 `main.c` USER CODE Includes 引入 `board/time_source.h` 和 `board/endpoints.h`。SystemClock/SystemPower 配好后，初始化库时基：

```c
if (!Board_TimeInit()) Error_Handler();
```

全部 `MX_*_Init` 完成后、`osKernelInitialize()` 之前登记端点：

```c
if (!Board_RegisterEndpoints()) Error_Handler();
```

在原有 `HAL_TIM_PeriodElapsedCallback` 内调用 `Board_TimeOnUpdate(htim)`，保留 Cube 对 `HAL_IncTick()` 的原调用且只调用一次。当前实现使用 TIM23、1 MHz 计数、ARR=999、APB2 /2，计时 IRQ 不得调用 FreeRTOS API，最长中断屏蔽时间要短于 1 ms。换定时器或时钟树时必须同步修改实现和校验。

在 `freertos.c` USER CODE Includes 引入 `app/app_init.h`，在 `MX_FREERTOS_Init()` 中创建一次初始化线程：

```c
if (!App_CreateInitTask()) Error_Handler();
```

`Task_Init` 在 RTOS 已运行时初始化所选 FDCAN 并创建所选任务。`g_app.created_mask` 只表示线程创建成功，不表示传感器或电机已有有效反馈。CAN 初始化失败时，独立的遥控和 IMU 任务仍会尝试启动。

## 板级端点和引脚如何选

`board_config.h` 是 CubeMX 句柄、端点名和 app 用途绑定的单一适配层；`bindings.hpp` 从这里取端点名称。示例默认启用 H723 的 FDCAN1/2/3、UART1/UART5 和 SPI2；UART 句柄选择表覆盖 UART1～UART10（按芯片实际支持情况启用）。若某 Cube 工程没有某个外设句柄，把对应 `MR_BOARD_*_AVAILABLE` 设为 `0`，避免引用不存在的 `hfdcanX`、`huartX` 或 `hspiX`。`MR_BOARD_FDCANX_REGISTER` 控制该 CAN 是否登记给 BSP；只登记 app 会用到的总线，并保证 `bindings.hpp` 指向已登记名称。所有 Cube 初始化的 FDCAN RAM 块仍会纳入共享 RAM 检查。

FDCAN 配置默认只支持每条总线一个标准过滤器和最多一个扩展过滤器，`board_config.h` 中的过滤器数量必须与 CubeMX 的 `Init.StdFiltersNbr` / `Init.ExtFiltersNbr` 相符。示例过滤器接受对应帧类型，具体消费者由 BSP 订阅决定。若项目需要多条硬件过滤规则，应扩展 `fdcan_endpoints.c` 并同步调整 `.ioc`。

端点登记只建立名字到 HAL 句柄的映射，不会自动启动收发、PWM 或设备。app 用 `board/bindings.hpp` 中的名字查找端点。GPIO 的端口和 pin 宏可在 `board_config.h` 里映射到 Cube `main.h` 名称；引脚模式、上拉、EXTI 边沿和 IRQ handler 由 CubeMX 管理。

H7 DMA 不能直接访问 DTCM。DR16、SPI 的 DMA 缓冲区必须在芯片 DMA 可达内存；启用 D-Cache 时还要处理 cache clean/invalidate 和对齐。模板策略只接受 RAM_D2 范围内的 `.dma_buffer`，并要求 D-Cache 关闭；`.map` 文件应确认 DMA 缓冲区实际地址。

## app 参数和扩展边界

- 麦轮底盘区定义轮序、反馈 ID、轮径、中心距、额外减速比、方向、速度范围和 PID。
- `chassis_aux` 区列出工程车履带与升降机构常见的 ID、方向、速度环和姿态限位。它只提供参数样例，底盘 app 需要实现实际机构装配与控制。
- `gimbal` 区当前两轴示例参数可直接被 `gimbal_task.cpp` 使用；`yaw_pitch_pitch` 区收纳步兵三轴 MIT 范围、每轴增益/限位、低/高位姿态、切换速度和稳定等待时间。
- `encoder_aux` 区给出工程车三台 M2006 的反馈 ID、反向配置、速度上限、位置/速度 PID 参数。要使用它，需在自己的 app 中创建电机和闭环。
- IMU 区选择 QEKF 或库支持的其他姿态算法，并配置 bias、采样/校准条件和传感器到机体的旋转矩阵。矩阵要按真实安装方向验证。
- 射击区包含摩擦轮、拨弹机构、热量控制和发射频率参数。

NUC/视觉协议、比赛模式、yaw-pitch-pitch 的具体状态机、机械臂运动学和输入源仲裁策略属于机器人应用行为。工程车与步兵可复用任务生命周期、DR16/IMU、端点登记和构建结构；这类业务逻辑应在自己的 `app/` 中实现，不应藏进通用 BSP。

底盘示例只做命令仲裁和四轮反馈观察，`control_enabled` 保持 false，不发送电机控制帧。两轴云台和射击示例也需要项目核对电机协议、端点、参数、授权条件后再接入实车。

## 主机侧 CmdCenter 示例验证

```sh
cmake -S examples/project_template/tests -B build/cmd-center-example -G Ninja
cmake --build build/cmd-center-example
ctest --test-dir build/cmd-center-example --output-on-failure
```

维护 MRLib 时，公共接口改变后同步更新模板与示例文档。复制到新项目的文件归项目自身维护，不会随子模块更新自动覆盖。
