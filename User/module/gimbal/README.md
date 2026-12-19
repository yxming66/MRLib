# 云台模块

直接使用具体类，项目负责电机装配、任务和输入仲裁：

- YawPitchGimbal：两轴，目标 yaw_rad/pitch_rad，提供 kNormal。
- YawPitchPitchGimbal：三轴，提供 kFolded/kLowFire/kHighFire；三轴 Normal 已移除。

每轴限位由 `AxisLimits` 配置。若某轴没有机械限位（例如滑环 yaw），将
`cyclic=true`；该轴的 min/max 会被忽略，输出目标按
`feedback + wrap_to_pi(target - feedback)` 取距离当前位置最近的等效角，
因此跨越 ±π 时目标不会跳变。非 cyclic 轴继续按 min/max 限幅。

三轴模式行为直接写在 yaw_pitch_pitch_gimbal.cpp 内，内部 AxisGroup 复用执行器
登记、反馈检查、限位、MIT 输出提交和故障停机，无公共 Controller/Behavior 框架。

## 三轴模式与补偿

折叠时三轴目标均为保存零点 0，头部水平。归一化后的两个 pitch 方向对头部仰角
作用相反：头部仰角 = pitch1 - pitch2。因此保持水平时 pitch2 = pitch1。
这个关系是相对底座的关节运动学，不使用空间方向目标或 IMU。

- Folded：先同时 yaw 限速回零与头部调平，保持 pitch1；两者稳定达标后，
  pitch1、pitch2 均以 transition_joint_speed_rad_s 各自直接回零，不再约束头部水平；
  最终保持三轴零位，仍然使能。
  对应 FoldYaw → FoldPitch → Folded，统一使用 position_tolerance_rad。
- LowFire：pitch1 过渡到 low_fire_pitch1_rad，到位后固定保持，开放 yaw/pitch2 目标。
- HighFire：pitch1 过渡到 high_fire_pitch1_rad，其余流程相同。

每次使能或改变模式都重新从实测角执行。工作模式执行 Leveling → Moving → Settling →
Working。Leveling 保持 pitch1，pitch2 限速跟随实测 pitch1 以先恢复水平；
Moving 中 pitch1、pitch2 以相同的 transition_joint_speed_rad_s 各自移向姿态角，
不跟随实测 pitch1、不约束头部水平。Settling 保持两轴目标为姿态角，
只要求各轴角度误差连续达标，不另检查速度或头部水平。姿态过渡不设超时停机。
实测角超出软件限位不触发失能；有限的目标角超限时截到边界继续输出。
因此补偿角被截断时可能无法调平，此时保持使能并等待到位条件满足。

pitch2_control_ready() 仅在 Working 为 true。默认过渡期间忽略 pitch2 输入；启用
SetPitch2TransitionControl 时，pitch2 在过渡期间追踪外部目标，目标变化受 transition_joint_speed_rad_s
限速。进入 Working 后，yaw 与 pitch2 在每个控制周期同时接收目标，不等待另一轴到位。
手动控制的摇杆积分也应在 ready=false 时暂停。高低位切换与中途
反向收折都重新调平。Folded 时忽略全部运动输入。Target.pitch1_rad 字段保留用于
完整关节目标结构及限位检查，实际 pitch1 输出始终由所选姿态决定。

## 反馈、使能与故障

`Register` 成功后进入 Ready。在这个状态下按周期调用 `PollFeedback()` 只读；使用应答式 DM 且项目允许时，`PollFeedback(true)` 附带限频的零刚度、零阻尼、零前馈 MIT 探测，不发使能帧。缺少反馈返回 `kInvalidFeedback`，仍可继续轮询。只有取得控制权后才调用 `Enable()`，随后周期调用 `Update()` 等待协议确认。`Enable()` 返回成功表示请求成功，不代表已经提交位置目标。

`feedback().health` 的 bit 0、1、2 对应 yaw、pitch1、pitch2（两轴时 bit 1 是 pitch）。`valid` 要求全轴测量有效；`ready(mask)` 还要求指定轴获得使能并且无故障。`submitted_mask` 是本周期提交成功的轴，`command()` 未提交的轴可能仍是历史值。

- 默认严格模式先采全组，任一测量失效则停机；等待某轴使能确认时整组保持探测，不提交正常控制。进入 Fault 后先 `Disable()`，检查返回值，再按项目策略重新授权。
- `continue_on_axis_failure = true` 时正常轴可继续。工作姿态需要两个 pitch 同时就绪，折叠还需要 yaw。缺少必需反馈时清空稳定计时并暂停联动；恢复时重新捕获实际角度和规划过渡。全部注册失败仍拒绝启动。
- `SetTargetAcceleration()` 保存轨迹信息；MIT 实际使用位置、速度、增益和前馈力矩，不直接传送加速度。

## 使用示例

```cpp
#include "module/gimbal/yaw_pitch_pitch_gimbal.hpp"
using Gimbal = mr::module::gimbal::YawPitchPitchGimbal;
Gimbal gimbal;
Gimbal::Config config{};
config.axes = {&yaw, &pitch1, &pitch2};
config.gains = {{{20.0f, 1.0f}, {16.0f, 0.8f}, {12.0f, 0.6f}}};
// 示例行程，必须按实际机械结构标定。高位需要 pitch2 >= 1.05 rad。
config.limits = {{{-3.14159265f, 3.14159265f},
                  {-0.02f, 1.5707963f}, {-0.8f, 1.5707963f}}};
config.low_fire_pitch1_rad = 0.35f;
config.high_fire_pitch1_rad = 1.05f;
config.transition_joint_speed_rad_s = 0.3f;
config.position_tolerance_rad = 0.05f;
config.settle_time_s = 0.1f;
// 实际代码检查所有返回值。
gimbal.Register(config);
gimbal.SetMode(Gimbal::Mode::kLowFire);
// 在 Ready 下每周期等待 PollFeedback(allow_probe) 成功，有授权后调用一次：
gimbal.Enable();
// 周期调用；展开完成后再从当前 command().position_rad[2] 接入 pitch2 目标。
gimbal.Update(0.002f);
```

姿态和过渡参数没有库内的机器人专属默认值，应由板级 robot_config 设置后传入。
transition_joint_speed_rad_s 同时约束调平、切换姿态和折叠时各关节目标的变化速度。
Register 检查三轴零位、低/高位的 pitch1 和 pitch2 补偿均在各自行程内，
也检查有限的正参数，拒绝不可达配置。

Enable 读取反馈、使能执行器并捕获当前位置，随后 Update 执行过渡与输出。
SetMode 可在 Ready/Enabled 调用，重复设置同一模式不重启过渡；SetTarget 仅在
Enabled 使用，拒绝非有限角度，有限角度按行程裁剪。Update 自行读取、暂存并提交
MIT 输出；总线多帧提交不是原子操作。Disable 清理过渡状态并释放执行器。

标定时保存折叠零点，模块不发送 SetZero。没有 IMU 时保持的是相对底座水平，
真实跟踪精度由零点、机构关系和电机控制决定。
