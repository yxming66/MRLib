#pragma once

#include "module/gimbal/detail/axis_group.hpp"

namespace mr::module::gimbal {

class YawPitchGimbal final {
 public:
  using Config = AxisConfig<2>;
  using Feedback = AxisFeedback<2>;
  using Command = AxisCommand<2>;
  enum class Mode : uint8_t { kNormal };
  struct Target { float yaw_rad = 0.0f; float pitch_rad = 0.0f; };

  Status Register(const Config& config);
  // 未使能时更新反馈；只在允许发送零增益 MIT 探测帧时传 true。
  Status PollFeedback(bool allow_probe = false) { return joints_.PollFeedback(allow_probe); }
  Status Enable();
  Status Disable();
  Status SetMode(Mode mode);
  Status SetTarget(const Target& target);
  // Samples feedback, executes the selected mode, and commits actuator output.
  Status Update(float dt_s);

  Mode mode() const { return mode_; }
  const Target& target() const { return target_; }
  const Feedback& feedback() const { return joints_.feedback(); }
  const Command& command() const { return joints_.command(); }
  Lifecycle lifecycle() const { return joints_.lifecycle(); }
  int8_t last_device_error() const { return joints_.last_device_error(); }
  int8_t last_relax_error() const { return joints_.last_relax_error(); }

 private:
  // 两个关节的通用电机管理、反馈和输出提交。
  detail::AxisGroup<2> joints_{};
  // 外部请求的 yaw/pitch 位置目标。
  Target target_{};
  // 当前两轴云台控制模式。
  Mode mode_ = Mode::kNormal;
};

}  // namespace mr::module::gimbal
