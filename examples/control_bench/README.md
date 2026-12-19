# 控制响应、监控与在线调参

这套示例用模拟的 PID 回路演示板端与上位机怎样协作。它不创建任务、不注册电机、不绑定串口或 USB。运行示例只需要主机 C/C++17 工具链、CMake 和 Ninja。参数仅在 RAM 中生效，重启使用项目传入的初值。

## 先跑回环

在 MRLib 根目录运行：

```sh
cmake -S . -B build/cmake-host -G Ninja -DMRLIB_BUILD_HOST_TESTS=ON
cmake --build build/cmake-host --target control_bench_host_tests system_analysis_host_tests monitor_host_tests parameter_host_tests
ctest --test-dir build/cmake-host -R "(control_bench|system_analysis|monitor|parameter)_host_tests" --output-on-failure
```

[回环程序](../../tests/component/control_bench_host_tests.cpp) 有两个真实的 `mr::link::BasicInstance<2>`。PC 将 `kp` 从 1 改为 2，模拟接收侧分两段送入字节。板端在下一控制周期处理请求；目标 1、反馈 0 时输出 2，回执和样本版本都是 1。模拟发送通道未就绪时保留回执，随后再发送。第二次请求试图修改控制周期，得到 `ReadOnly`，`kp` 和版本均保持不变。

## 模块如何选

| 公开目标 | 能力 | 边界 |
| --- | --- | --- |
| `mr::component_system_analysis` | [激励](../../User/component/system_analysis/excitation.hpp)、[阶跃](../../User/component/system_analysis/step_response.hpp)、[定频响应](../../User/component/system_analysis/sine_response.hpp) | 不依赖通信；每个试验使用独立对象 |
| `mr::component_monitor` | [Channel](../../User/component/monitor/channel.hpp) 传整条值快照 | 一个写者、一个读者，满时拒绝新样本 |
| `mr::component_parameter` | [Transaction](../../User/component/parameter/transaction.hpp) 校验、应用和回读 | 同时只接受一个请求，通信任务不直接改控制器 |

使用 [bench.hpp](bench.hpp) 时把本目录的两个头文件复制到项目，链接 `mr::component_controller`、`mr::component_mrlink`、`mr::component_monitor`、`mr::component_parameter`。需要激励或分析再链接 `mr::component_system_analysis`。这些组件不依赖 HAL/RTOS，工程决定调度和传输。

## 板端调度顺序

1. 初始化一次 `bench::Bench` 和 MRLink。配置接收与发送缓存、发送回调，检查 `bench.Init()` 和 `bench.Bind(link, clock_ms)`。时钟函数签名为 `uint32_t clock_ms()`。项目可传入 `bench::Settings` 替代默认值。
2. 通信任务将完整或分段收到的字节交给 `link.PushBytes`，然后 `link.Dispatch()`。请求时间戳取自本板分发回调；排队前的链路延迟不在 100 ms 限制内。通信中断如需转交字节，应使用项目已有的同步机制。
3. 控制任务在每个固定周期调用 `bench.Step(now_ms, allow_tuning, target, feedback, output)`。示例按配置周期计算 PID，默认 1000 µs；输出限幅 ±5，单位由被测量定义。返回 false 时本周期输出不可用。写权限由项目在执行时判断，只在台架已授权、执行器撤权时放开。成功更换参数会清控制历史，带载无扰切换需另行设计。
4. 通信任务周期调用 `bench.Service(link)`，一次至多发送一帧。回执优先，发送回调拒绝时下次重试。监控读取最新一条，旧积压会跳过，发送失败的样本不会重发。接收端用序号看间断，`dropped` 只统计生产者因队列满而拒绝的样本。发送回调返回成功只表示本地接受。

`Bench` 内部监控容量为 16 条。需要完整曲线时，直接在等周期采样侧分析，或使用独立 `Channel` 的 `Pop()` 并检查序号；不要对 `ReadLatest()` 得到的稀疏数据假定 1 kHz。`active()` 和 `version()` 属于控制线程，通信线程通过回执取得实际参数。

## MRLink 主题和参数协议

下表为 [protocol.hpp](protocol.hpp) 的载荷，外层使用 MRLink 帧。字段按表中先后排列，整数和 32 位浮点均显式小端编码。主题号只在这个示例里约定，接入项目先检查冲突。

| 主题 | 字节数 | 载荷 |
| --- | ---: | --- |
| `0x70` 请求 | 25 | `id:u32, expected_version:u32, operation:u8, settings` |
| `0x71` 回执 | 25 | `id:u32, version:u32, result:u8, settings` |
| `0x72` 监控 | 28 | `sequence:u32, timestamp_ms:u32, dropped:u32, target:f32, feedback:f32, output:f32, parameter_version:u32` |

`settings` 固定 16 字节，依次是 `kp:f32 [0,10]`、`ki:f32 [0,5]`、`kd:f32 [0,1]`、`period_us:u32 [100,10000]`。周期只读，替换时原样带回；非有限增益会被拒绝。

PC 先发 `Read=0`，收到回执后复制整份参数、修改目标字段，携带当前版本发送 `Replace=1` 或 `RestoreDefaults=2`。读和恢复也发送完整固定长度载荷。初始版本 0，仅成功写入才递增。回执总是带生效值，结果依次为 `Current=0`、`Applied=1`、`Invalid=2`、`ReadOnly=3`、`VersionConflict=4`、`NotAllowed=5`、`ApplyFailed=6`、`Expired=7`。写请求送到控制侧超过 100 ms 就失效。

按 `id` 匹配回执，一次只发一个请求。忙时额外请求被拒绝并计入 `busy()`，不会产生第二个回执。超时后先读回实际版本；`id` 用于关联，不是去重键。项目自定义应用函数要先验证并构造临时对象，成功后再替换，失败时不能提前修改旧对象。

## 怎样测响应

[可运行的一阶系统例子](../host_project/app/main.cpp) 每毫秒采一点，输入从 0 变到 1，运行 100 点。更完整的数值用例见[响应测试](../../tests/component/system_analysis_host_tests.cpp)。

- `Excitation::Start()` 设置偏置、幅值、采样率和点数。阶跃的第一个点已经是 `offset + amplitude`，起始值需提前测定。正弦及线性扫频的频率必须大于 0 且低于采样率的一半。`Next()` 返回 false 时结束，项目应交还控制权；它不替项目发停机命令。
- `StepResponse::Start(initial, target, sample_hz)` 后逐点 `Add(measured)`。支持负阶跃。`rose` 成立后看 10% 到 90% 的上升时间；默认连续 10 点落在阶跃幅值的 ±2% 内才 `settled`，离开后重新计时。时间单位秒，`steady_error` 为本次连续带内的目标减测量均值。
- `SineResponse` 每次测一个固定频率。跳过初始暂态，再用相同时刻的实际输入和输出调用 `Add(input, output)`；至少一周期且不少于四点。`Measure()` 成功后读幅值比和相位差（rad，滞后为负）。扫频用于激励，不能把整段变频数据按单个频率拟合。存在丢样或无可辨信号时应重测。
