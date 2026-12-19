# Chassis module

`Chassis` directly binds caller-owned `mr::motor::IMotor` instances. Wheel geometry, per-wheel radius, inverse/forward kinematics, wheel speed control and torque output all live in this module; there is no separate wheel device wrapper.

Configure `ChassisConfig::kinematics`, `wheel_radius_m`, speed limits and wheel velocity PID, then call `Register(config, motors)` in kinematic wheel order. Motor objects retain motor-specific configuration, including any motor-side gearbox ratio. The chassis reads motor output-shaft position, speed and torque from `MotorState`, converts angular speed to wheel-edge linear speed using its configured radius, and runs chassis kinematics in m/s and rad/s.

The periodic flow is `UpdateFeedback(now_ms) -> SetCommand(body_velocity) -> Step(dt_s) -> CommitOutput()`. `CommitOutput()` stages torque commands on each motor; the shared motor command bus performs the actual CAN transmission.

## 反馈与降级

`feedback().health` 按运动学配置的轮序编号。`online_mask` 是驱动报告，`valid_mask` 通过机构校验后才置位。使用带 `now_ms` 的更新入口，和 CAN 接收时间戳保持同一时钟。严格模式会采集全部车轮，再处理反馈故障。严格模式的注册不完整时必须重新注册成功才能使能，不能通过 `Relax()` 跳过。即使允许降级，停机失败仍返回 `kDeviceError`。

只有在项目确实允许缺轮时设置 `continue_on_wheel_feedback_loss`。缺测轮参与正解的值来自历史有效轮速，无历史时使用零，`substituted_mask` 标记这些轮。即使 `UpdateFeedback()` 返回 `kOk`，只要使用替代值，`valid` 就是 false，停车锁位也会重置。上层须判断估计是否可用，不能把替代值当作测量或长期积分成里程。

RM 总线由同一任务执行 `BeginCycle()`，收齐各机构命令后再 `Flush()`。`submitted_mask` 只代表电机已接受提交，实际发送结果另查 `Flush()`；错误路径也要清理槽位。见[示例周期](../../../examples/project_template/app/rm_chassis_cycle.hpp)。
