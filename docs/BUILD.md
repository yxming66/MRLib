# 构建入口

仓库提供两种 CMake 使用方式：仓库自身的主机构建用于回归测试；机器人工程使用已登记的 `mr::...` target 获得组件和传递依赖。主机构建不依赖 STM32 HAL，也不生成可烧录固件。

## 构建和回归测试库

```powershell
cmake -S . -B build/cmake-host -G Ninja `
  -DMRLIB_BUILD_HOST_TESTS=ON
cmake --build build/cmake-host
ctest --test-dir build/cmake-host --output-on-failure
```

当前包括 C11 基础组件、C++17 基础组件、滤波、计时、姿态/校准/告警服务、RM/DM/LZ 电机协议 fake-CAN 路径、C PID 核心、C++ PID/旧参数适配、机械臂、底盘运动学和统一底盘模块以及矩阵/轨迹、固定存储和几何有效性等测试。默认配置共 46 项，包含命令仲裁、任务与机构故障恢复、响应分析、监控并发和参数事务。测试直接编译实际 C AHRS、滤波、PID 适配、CRC16、C++ timer 和 RM/DM/LZ protocol；电机总线使用注入的 CanPort 测试替身，不需要 STM32 HAL/RTOS。

滤波测试检查截止频率处的 -3 dB 响应、陷波中心衰减、C/C++ 一致性与变周期切换；服务测试检查重复/过期反馈、实际采样间隔、重新校准和告警保持。上述主机测试不验证真实 CAN 外设或板级运行；H723 固件链接由独立示例验证。

PID 测试使用独立 PI 预期值验证积分输出限幅、饱和恢复和斜率限制；验证微分首帧、显式 dt、算术/滤波错误时保持控制历史，以及三种微分模式下旧 C 入口与 C++ 接口的一致性。底盘模块测试确认非法 PID/反馈超时配置在设备注册前被拒绝，反馈超时触发安全放松，uint32 毫秒时钟回绕可正确处理。

RM 命令组测试检查 M2006/M3508/GM6020 的地址映射、四槽大端帧编码、不同帧组缓存隔离和非法节点/槽位拒绝。fake-CAN 协议测试编译真实 RM/DM/LZ 协议源，通过 CanPort 注入发送/接收，检查零电流 Relax、发送失败重试、失败命令缓存隔离、地址边界、非有限输入拒绝及 enable/disable 状态更新。测试替身不代表真实 BSP、固件或硬件行为已经验证。

## 新建主机项目

复制或阅读 examples/host_project 的普通 CMakeLists.txt 和 app/main.cpp，设置库路径，直接运行：

```sh
cmake -S examples/host_project -B build/manual-consumer -G Ninja
cmake --build build/manual-consumer
ctest --test-dir build/manual-consumer --output-on-failure
```

不需要 Python、YAML、生成头或 CLI。所有 target 的源、include 与依赖直接定义在 cmake/MrTargets.cmake；新增功能只更新对应 CMake 声明。

示例复制到独立目录后，配置时加 `"-DMR_LIBRARY_ROOT=D:/path/to/MRLib"`。H7 模板在本板 Cube 目录中使用相同参数选择库，Cube 源码由 `add_subdirectory(cmake/stm32cubemx)` 接入。完整过程见 [新项目接入](NEW_PROJECT.md)。

## 作为子目录使用

STM32 应用的既有 CMake 工程可把本库作为 Git submodule 引入，再链接所需功能：

```cmake
add_subdirectory(external/MRLib)
target_link_libraries(robot_firmware PRIVATE
    mr::robotics_arm
    mr::module_chassis
)
```

公共目标由 [MrTargets.cmake](../cmake/MrTargets.cmake) 维护，传递 `User` 头文件路径和已声明的依赖。Cube 若已对固件调用 plain 形式的 `target_link_libraries`，同一目标也要用 plain 形式（不加 `PRIVATE`）。

| Target | 用途 |
| --- | --- |
| `mr::component_math`、`mr::component_filter`、`mr::component_controller`、`mr::component_trajectory` | 数学、滤波、控制和轨迹头文件 |
| `mr::component_timer`、`mr::component_mrlink` | 计时实现、MRLink 协议和 CRC16 |
| `mr::component_system_analysis`、`mr::component_monitor`、`mr::component_parameter` | [激励与分析、监控、参数事务](../examples/control_bench/README.md)，独立选择 |
| `mr::robotics_core`、`mr::robotics_chassis`、`mr::robotics_arm` | 旋转与变换、底盘运动学、机械臂算法 |
| `mr::device_motor`、`mr::device_motor_controller`、`mr::device_soft_limit_learning` | RM/DM/LZ 电机协议、控制器和软限位学习 |
| `mr::device_hi12`、`mr::module_attitude` | HI12 驱动接口、姿态估计（含 `ahrs.c`，应用显式选算法） |
| `mr::module_chassis`、`mr::module_gimbal`、`mr::module_shoot`、`mr::module_stair_assist` | 底盘、云台、发射与台阶机构 |
| `mr::module_audio`、`mr::module_cloudmusic` | 音符播放、外部播放列表与曲目控制 |

板级工程仍负责 HAL、RTOS、启动文件、链接脚本、BSP 和具体设备适配。C 滤波 API 单独编译 `User/component/filter/filter.c`，不要重复加入已由目标编译的源。详细接口见 [基础服务接口](USER_SERVICES.md)。

共享 PID 核心为 `component/controller/pid_core.h`，C11 和 C++17 均可使用，无需额外源文件；C++ `pid.hpp` 通过既有 `mr::component_controller` 使用。旧 `PID_Init/Calc/Reset` 入口需显式编译 `User/component/pid.c`；PID 自身不再需要链接 `filter.c`，滤波计算直接复用头文件核心。

曲谱无需加入公共依赖，应用显式添加 `resources/music` 中的单曲源文件，见 `examples/music/README.md`。


FDCAN 回归编译真实 BSP 和 H7 board 过滤函数，覆盖端点校验、失败回滚/锁定、FIFO 隔离、恢复失败和 CAN FD 帧；H7 时间源回归编译真实 board 实现，覆盖 pending/读取期间溢出和 HAL tick 回绕。两者使用 HAL/CMSIS 测试替身，不能代替实机时序验证。接入见 [FDCAN](FDCAN_BINDINGS.md)、[时间源](TIME_SOURCE.md)。

MRLink 可移植协议使用导出目标 `mr_component_mrlink`，主机测试不使用 HAL/CMSIS stub。
通道生命周期回归额外编译实际 UART/SPI/GPIO/BMI088/DR16 源，用模拟 HAL 检查调用次序和所有权；包含 GPIO 单线屏蔽、SPI 端点注入以及 BMI088 初始化冲突/回滚。
可选真实 H723/Cortex-M7 编译检查：

```powershell
py -3 tools/check_user_io_h7.py --board-root D:/STM32Projects_HAL/board-H7/zzrobot
```

该检查只读参考工程，以 `-Werror`、严格 C11/C++17、无异常/RTTI 编译 14 份实际源及装配例子，包含显式传入 GPIO/SPI 的 BMI088 接口。
不执行完整固件链接、烧录、Cache 实测或实时性验收。

作为子目录引入库时，父工程应先声明 `project(... LANGUAGES C CXX)`，因为库含有 C 与 C++ 导出目标。


## H723 板级模板

[H7 模板](../examples/project_template/README.md) 提供可复制的 app、board 和 CMake 片段，配合项目的 Cube 工程编译。`app/robot_config.hpp` 定义参数，`board/bindings.hpp` 绑定端点。详见[板级接入](BOARD_INTEGRATION.md)。

旧 GUI 勾选配置、两套项目 YAML/Schema、Python 装配/任务生成、JSON target 清单及 mrctl 已删除。公共依赖只在 CMake 中维护；初始来源 manifest 仍保留历史记录。

PWM/蜂鸣器回归编译真实源，覆盖端点登记、共享 timer 改频拒绝、16/32 位计数、脉宽/占空比边界和 HAL 错误。板级登记和迁移见 [PWM 接入](PWM_BINDINGS.md)。
