#pragma once

#include "module/gimbal/detail/axis_group.hpp"

namespace mr::module::gimbal {

// 三轴 yaw-pitch-pitch 云台特化：负责姿态模式、俯仰过渡和轴组输出。
// 电机注册、反馈采样、使能/释放及底层命令提交由 AxisGroup 完成。
class YawPitchPitchGimbal final {
 public:
  // 本云台特有的配置；三轴通用配置继承自 AxisConfig<3>。
  struct Config : AxisConfig<3> {
    // 姿态与过渡参数由板级 robot_config 传入，库模块不提供机器人专属默认值。
    float low_fire_pitch1_rad;          // 低位模式下 pitch1 目标角，单位 rad。
    float high_fire_pitch1_rad;         // 高位模式下 pitch1 目标角，单位 rad。
    float transition_joint_speed_rad_s; // 姿态切换时各关节目标的统一最大变化速度，单位 rad/s。
    float position_tolerance_rad;       // 关节到位/头部水平判断的角度容差，单位 rad。
    float settle_time_s;                // 达到容差后要求连续保持的稳定时间，单位 s。
  };
  // 三轴反馈，轴顺序为 yaw、pitch1、pitch2。
  using Feedback = AxisFeedback<3>;
  using Command = AxisCommand<3>;
  // 低位射击和高位射击模式使用不同的 pitch1 姿态角。
  enum class Mode : uint8_t { kFolded, kLowFire, kHighFire };
  // 状态机当前执行的过渡或工作阶段。
  enum class Stage : uint8_t {
    kInactive,
    kLeveling, //头部调平
    kMoving, //切换模式姿态
    kSettling, //等待稳定
    kWorking,
    kFolded,//折叠完成
    kFoldYaw, //第一步yaw回正
    kFoldPitch,//第二部pit回正
  };
  // 三个关节的位置目标，单位为弧度。
  struct Target {
    float yaw_rad = 0.0f;
    float pitch1_rad = 0.0f;
    float pitch2_rad = 0.0f;
  };

  // 注册三轴及本特化的姿态参数，并验证姿态目标在机械限位内可达。
  Status Register(const Config& config);
  // 未使能时更新反馈；只在允许发送零增益 MIT 探测帧时传 true。
  Status PollFeedback(bool allow_probe = false) { return joints_.PollFeedback(allow_probe); }
  // 使能轴组，并从当前反馈建立过渡起点。
  Status Enable();
  // 释放轴组并将状态机重置为非活动阶段。
  Status Disable();
  // 切换姿态模式；使能中切换会触发过渡。
  Status SetMode(Mode mode);
  // 设置三轴位置目标；超出限位的值会按轴组规则限幅。
  Status SetTarget(const Target& target);
  // 设置三轴速度前馈目标。
  Status SetTargetVelocity(const std::array<float, 3>& velocity_rad_s);
  // 设置三轴加速度前馈；当前 MIT 输出不直接使用该项，但会保存在命令快照中。
  Status SetTargetAcceleration(const std::array<float, 3>& acceleration_rad_s2);
  // 开启后允许视觉目标在姿态切换期间继续控制 pitch2。
  void SetPitch2TransitionControl(bool enabled) { pitch2_transition_control_ = enabled; }
  // 采样反馈、推进姿态状态机，并将本周期目标交给轴组提交。
  Status Update(float dt_s);

  // 当前姿态模式。
  Mode mode() const { return mode_; }
  // 当前状态机阶段。
  Stage stage() const { return stage_; }
  // 仅在姿态切换完成后，外部才可持续控制 pitch2。
  bool pitch2_control_ready() const { return stage_ == Stage::kWorking; }
  // 折叠零位代表水平；两俯仰关节方向相反，头部角度为 pitch1 - pitch2。
  float head_pitch_rad() const { return feedback().angles[1] - feedback().angles[2]; }
  // 最近一次接受的位置目标。
  const Target& target() const { return target_; }
  // 轴组最近一次采样的三轴反馈。
  const Feedback& feedback() const { return joints_.feedback(); }
  // 轴组当前准备提交的三轴位置命令。
  const Command& command() const { return joints_.command(); }
  // 底层轴组生命周期状态。
  Lifecycle lifecycle() const { return joints_.lifecycle(); }
  // 最近一次电机设备操作错误码。
  int8_t last_device_error() const { return joints_.last_device_error(); }
  // 最近一次释放电机操作错误码。
  int8_t last_relax_error() const { return joints_.last_relax_error(); }

 private:
  // 处理低位/高位射击姿态之间的过渡。
  Status UpdateTransition(float dt_s);
  // 处理回到折叠零位的过渡。
  Status UpdateFold(float dt_s);
  // 以当前反馈为起点初始化模式过渡。
  void BeginTransition();
  // 根据反馈判断头部是否已回到水平容差范围。
  bool IsLevel() const;
  // 返回当前模式对应的 pitch1 姿态角。
  float PostureAngle() const;

  // 三个关节的通用管理与电机命令提交。
  detail::AxisGroup<3> joints_{};
  // 外部请求的位置目标。
  Target target_{};
  // 外部请求的速度与加速度前馈。
  std::array<float, 3> target_velocity_rad_s_{};
  // 每周期输出时随位置和速度一同记录的加速度前馈。
  std::array<float, 3> target_acceleration_rad_s2_{};
  // 注册时保存的特化配置。
  Config config_{};
  // 当前模式与状态机阶段。
  Mode mode_ = Mode::kFolded;
  Stage stage_ = Stage::kInactive;
  // 模式变化后，等待 Update() 从最新反馈启动过渡。
  bool transition_requested_ = false;
  // 是否允许过渡期间外部控制 pitch2。
  bool pitch2_transition_control_ = false;
  // 状态机逐周期平滑推进的内部三轴命令。
  std::array<float, 3> transition_command_{};
  // 姿态处于容差范围内的累计稳定时间。
  float settled_s_ = 0.0f;
};

}  // namespace mr::module::gimbal
