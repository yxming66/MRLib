# 射击任务示例

`shoot.cpp` 将 MRLib 射击模块绑定到两台 M3508 摩擦轮电机和一台 M2006 拨弹电机，通过 `PeriodicTask` 周期读取反馈、更新模块并批量发送 CAN 命令。上层可调用 `app::shoot::SubmitCommand()` 提交射击命令、调用 `SubmitHeatData()` 更新热量状态，并用 `ReadSnapshot()` 观察目标与反馈。

## 接入步骤

1. 在 `board/bindings.hpp` 确认 FDCAN3，在 `app/robot_config.hpp` 按本车硬件填写电机 ID、安装方向、摩擦轮转速、PID、拨弹盘齿数和热量参数。当前值来自 infantry 示例，只能作为配置格式示例。
2. 确认端点登记已包含目标 CAN 总线，且 CAN 过滤器能接收电机反馈。
3. 配置时添加 `-DMR_EXAMPLE_ENABLE_SHOOT=ON`。模板会编译 `shoot.cpp`，链接 `mr::module_shoot`，并在 `Task_Init` 中调用 `CreateShootTask()`。
4. 应用根据裁判系统或上位机数据调用 `SubmitHeatData()`。没有授权时仅轮询反馈；由运行切到撤权或命令超时，释放电机并刷新一次零输出。热量数据独立超时。故障或失联后须先松开扳机。`ReadSnapshot()` 中的 `health` 表示模块状态，`flush_attempted/flush_result` 表示总线提交。任务故障后另查 `stop_attempted/stop_flush_result`，可区分原周期发送失败和停机零帧发送失败。

任务源文件在包含 `robot_config.hpp` 前定义 `MRLIB_APP_SHOOT_TASK`，只有选用该任务时才启用 `params::shoot` 参数段。射击任务不会自行决定遥控拨杆映射，项目应在上层将当前模式转换为 `mr::module::shoot::Command` 后提交。
