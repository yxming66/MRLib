# 两轴云台示例

`MR_EXAMPLE_ENABLE_GIMBAL=ON` 在 FDCAN2 装配两台 DM4310 V1.2，默认 2 ms 周期。检查 `robot_config.hpp` 的电机 ID、反馈 ID、减速比、反向、MIT 增益、限位和 `MotorConfig` 的协议量程。`gimbal_assembly.cpp` 持有设备与受保护快照；`gimbal_task.cpp` 处理授权、时间戳和坐标转换；`YawPitchGimbal` 负责关节控制。

项目命令中心向 `SubmitGimbalCommand` 交付目标，底座姿态任务向 `SubmitGimbalBaseYaw` 交付航向。示例不默认为任何拨杆分配控制权。两处时间戳均来自同一板的毫秒时钟，不能用任务每次读取时刻替代原采样时刻。`ReadGimbalStatus` 返回任务快照，以下接口只在任务上下文调用。

```cpp
app::SubmitGimbalBaseYaw({base_yaw_rad, imu_sample_ms, imu_valid});
app::SubmitGimbalCommand({world_yaw_rad, pitch_rad, source_ms, source_valid, enabled});
```

- 上电、输入超时或跟踪中断线后，先收到有效的 `enabled=false`，再由新鲜的 `enabled=true` 授权。等待输入时仍更新心跳，默认只读。显式打开 `kAllowProbe` 后空闲时可发限频的零增益 MIT 应答探测。
- 有授权、无反馈时进入 `kWaitingFeedback`，请求探测；有测量但未获使能确认时为 `kWaitingEnable`。两轴本周期都提交成功后才标记 `kTracking`。配置、输出与调度错误进入 `kFault`。
- 目标关节 yaw 为 `wrap_to_pi(世界目标航向 − 底座世界航向 − 安装零偏)`，pitch 是限速后的关节角。**此变换要求 IMU 固定在底座。** 若使用头部 IMU，应另做头部世界角外环，不能把头部 yaw 填成底座 yaw。单独打开板载 IMU 开关不会自动绑定安装位置。
