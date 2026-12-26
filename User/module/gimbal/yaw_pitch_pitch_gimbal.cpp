#include "module/gimbal/yaw_pitch_pitch_gimbal.hpp"
#include <algorithm>
#include <cmath>

namespace mr::module::gimbal {
namespace {
// 将当前命令按最大步长推进到目标附近，用于限制姿态过渡速度。
float Approach(float current, float goal, float step) {
  return current + std::clamp(goal - current, -step, step);
}
float NearestEquivalentZero(float angle, const AxisLimits& limits) {
  constexpr float kTwoPi = 6.2831853071795864769f;
  float turns = std::round(angle / kTwoPi);
  if (!limits.cyclic) {
    const float min_turn = std::ceil(limits.min_rad / kTwoPi);
    const float max_turn = std::floor(limits.max_rad / kTwoPi);
    turns = std::clamp(turns, min_turn, max_turn);
  }
  return turns * kTwoPi;
}
// 检查角度有限且位于机械限位内；配置校验阶段不做静默限幅。
bool Within(float angle, const AxisLimits& limits) {
  if (limits.cyclic) return component::math::is_finite_scalar(angle);
  return component::math::is_finite_scalar(angle) && angle >= limits.min_rad && angle <= limits.max_rad;
}
}

// 校验折叠/高位姿态参数和机械可达性，然后注册底层三轴。
Status YawPitchPitchGimbal::Register(const Config& config) {
  if (lifecycle() != Lifecycle::kUninitialized) return Status::kInvalidState;
  // Every posture needs pitch2=pitch1 for a level head. Never silently clamp
  // an unreachable compensation angle or expand a user's mechanical limits.
  for (float angle : {0.0f, config.high_fire_pitch1_rad})
    if (!Within(angle, config.limits[1]) || !Within(angle, config.limits[2]))
      return Status::kInvalidConfiguration;
  if (!Within(0.0f, config.limits[0])) return Status::kInvalidConfiguration;
  for (float value : {config.transition_joint_speed_rad_s, config.position_tolerance_rad,
                     config.settle_time_s})
    if (!component::math::is_positive_scalar(value)) return Status::kInvalidConfiguration;
  const Status result = joints_.Register(config);
  if (result == Status::kOk) config_ = config;
  return result;
}

// 使能轴组，以当前反馈作为目标起点，并启动相应模式的进入流程。
Status YawPitchPitchGimbal::Enable() {
  const Status result = joints_.Enable();
  if (result == Status::kOk) {
    target_ = {feedback().angles[0], feedback().angles[1], feedback().angles[2]};
    transition_requested_ = true;
    stage_ = mode_ == Mode::kFolded ? Stage::kFoldYaw : Stage::kLeveling;
  }
  return result;
}

// 释放轴组并清除本云台状态机的活动阶段。
Status YawPitchPitchGimbal::Disable() {
  const Status result = joints_.Disable();
  stage_ = Stage::kInactive;
  transition_requested_ = false;
  target_velocity_rad_s_ = {};
  target_acceleration_rad_s2_ = {};
  return result;
}

// 接受有效模式；模式改变时请求状态机在下次 Update 中重新开始过渡。
Status YawPitchPitchGimbal::SetMode(Mode mode) {
  if (lifecycle() != Lifecycle::kReady && lifecycle() != Lifecycle::kEnabled)
    return Status::kInvalidState;
  switch (mode) {
    case Mode::kFolded:
    case Mode::kHighFire:
      if (mode != mode_) {
        mode_ = mode;
        transition_requested_ = true;
        if (lifecycle() == Lifecycle::kEnabled)
          stage_ = mode_ == Mode::kFolded ? Stage::kFoldYaw : Stage::kLeveling;
      }
      return Status::kOk;
  }
  return Status::kInvalidArgument;
}

// 更新外部位置目标：先拒绝 NaN/无穷值，再按轴组机械限位裁剪。
Status YawPitchPitchGimbal::SetTarget(const Target& target) {
  if (lifecycle() != Lifecycle::kEnabled) return Status::kInvalidState;
  const std::array<float, 3> angles{target.yaw_rad, target.pitch1_rad, target.pitch2_rad};
  if (!joints_.AreFinite(angles))
    return Status::kInvalidArgument;
  const auto bounded = joints_.ClampAngles(angles);
  target_ = {bounded[0], bounded[1], bounded[2]};
  return Status::kOk;
}

// 更新三轴速度前馈。只有云台已使能且所有速度均为有限值时才接受。
Status YawPitchPitchGimbal::SetTargetVelocity(
    const std::array<float, 3>& velocity_rad_s) {
  if (lifecycle() != Lifecycle::kEnabled) return Status::kInvalidState;
  if (!joints_.AreFinite(velocity_rad_s)) return Status::kInvalidArgument;
  target_velocity_rad_s_ = velocity_rad_s;
  return Status::kOk;
}

Status YawPitchPitchGimbal::SetTargetAcceleration(
    const std::array<float, 3>& acceleration_rad_s2) {
  if (lifecycle() != Lifecycle::kEnabled) return Status::kInvalidState;
  if (!joints_.AreFinite(acceleration_rad_s2)) return Status::kInvalidArgument;
  target_acceleration_rad_s2_ = acceleration_rad_s2;
  return Status::kOk;
}

// 将射击模式映射到 pitch1 的姿态目标角。
float YawPitchPitchGimbal::PostureAngle() const {
  switch (mode_) {
    case Mode::kHighFire: return config_.high_fire_pitch1_rad;
    case Mode::kFolded: return 0.0f;
  }
  return 0.0f;
}

// 以当前关节反馈初始化过渡命令，避免模式切换时目标突然跳变。
void YawPitchPitchGimbal::BeginTransition() {
  transition_command_ = feedback().angles;
  fold_yaw_target_rad_ = NearestEquivalentZero(feedback().angles[0], config_.limits[0]);
  settled_s_ = 0.0f;
  stage_ = mode_ == Mode::kFolded ? Stage::kFoldYaw : Stage::kLeveling;
  transition_requested_ = false;
}

// 两个俯仰轴方向相反，使用头部合成角判断是否水平。
bool YawPitchPitchGimbal::IsLevel() const {
  const auto& limits = config_.limits[2];
  const float reachable_pitch2 = limits.cyclic
      ? feedback().angles[1]
      : std::clamp(feedback().angles[1], limits.min_rad, limits.max_rad);
  return std::fabs(feedback().angles[1] - reachable_pitch2) <=
         config_.position_tolerance_rad;
}

// 每周期先由 AxisGroup 更新反馈，再按工作、折叠或姿态过渡状态计算输出。
Status YawPitchPitchGimbal::Update(float dt_s) {
  const Status result = joints_.BeginUpdate(dt_s);
  if (result != Status::kOk) return result;
  // 调平/姿态需要两个 pitch；折叠还要求 yaw。缺轴时不累计稳定时间，
  // 但非折叠模式下 yaw 仍可独立响应，离线侧只是被模块跳过。
  const auto& measured = feedback();
  const uint32_t required = mode_ == Mode::kFolded ? 0x7u : 0x6u;
  const auto recovered = joints_.recovered_mask();
  if (recovered & 1u) {
    target_.yaw_rad = measured.angles[0];
    target_velocity_rad_s_[0] = target_acceleration_rad_s2_[0] = 0;
  }
  if (recovered & required) {
    transition_requested_ = true;
    target_.pitch2_rad = measured.angles[2];
    target_velocity_rad_s_ = {};
    target_acceleration_rad_s2_ = {};
  }
  if (mode_ == Mode::kFolded && !measured.health.ready(required)) {
    transition_requested_ = true;
    settled_s_ = 0;
    stage_ = Stage::kInactive;
    auto hold = measured.angles;
    return joints_.WriteOutput(hold);
  }
  if (mode_ != Mode::kFolded && !measured.health.ready(required)) {
    transition_requested_ = true;
    settled_s_ = 0;
    stage_ = Stage::kInactive;
    auto hold = measured.angles;
    if (measured.health.ready(1u)) hold[0] = target_.yaw_rad;
    return joints_.WriteOutput(hold);
  }
  if (transition_requested_) BeginTransition();
  if (stage_ == Stage::kWorking)
    return joints_.WriteOutput({target_.yaw_rad, PostureAngle(), target_.pitch2_rad},
                               target_velocity_rad_s_, target_acceleration_rad_s2_);
  if (stage_ == Stage::kFolded)
    return joints_.WriteOutput({fold_yaw_target_rad_, 0.0f, 0.0f});
  if (mode_ == Mode::kFolded) return UpdateFold(dt_s);
  return UpdateTransition(dt_s);
}

// 折叠流程分两步：先回正 yaw 并将头部调平，再让两个 pitch 轴回零。
Status YawPitchPitchGimbal::UpdateFold(float dt_s) {
  const auto& actual = feedback().angles;
  const float tolerance = config_.position_tolerance_rad;
  transition_command_[0] = Approach(transition_command_[0], fold_yaw_target_rad_,
                                     config_.transition_joint_speed_rad_s * dt_s);
  const bool yaw_ready = std::fabs(transition_command_[0] - fold_yaw_target_rad_) < 1.0e-6f &&
      std::fabs(actual[0] - fold_yaw_target_rad_) <= tolerance;
  const bool level = std::fabs(head_pitch_rad()) <= tolerance;
  if (stage_ == Stage::kFoldYaw) {
    // Return yaw and level the head concurrently; hold pitch1 until both settle.
    transition_command_[2] = Approach(transition_command_[2], actual[1],
                                       config_.transition_joint_speed_rad_s * dt_s);
    settled_s_ = yaw_ready && level ? settled_s_ + dt_s : 0.0f;
    if (settled_s_ >= config_.settle_time_s) {
      stage_ = Stage::kFoldPitch;
      settled_s_ = 0.0f;
    }
  } else if (stage_ == Stage::kFoldPitch) {
    // Both joints return directly to zero at the same target speed. No head
    // leveling gate or feedback-following compensation during this phase.
    for (size_t i = 1; i < 3; ++i)
      transition_command_[i] = Approach(transition_command_[i], 0.0f,
                                         config_.transition_joint_speed_rad_s * dt_s);
    bool ready = yaw_ready;
    for (size_t i = 1; i < 3; ++i)
      ready = ready && std::fabs(transition_command_[i]) < 1.0e-6f &&
          std::fabs(actual[i]) <= tolerance;
    settled_s_ = ready ? settled_s_ + dt_s : 0.0f;
    if (settled_s_ >= config_.settle_time_s) {
      target_ = {fold_yaw_target_rad_, 0.0f, 0.0f};
      transition_command_ = {fold_yaw_target_rad_, 0.0f, 0.0f};
      stage_ = Stage::kFolded;
    }
  }
  return joints_.WriteOutput(transition_command_);
}

// 高位姿态进入流程；可选地允许视觉在过渡中同时驱动 pitch2。
Status YawPitchPitchGimbal::UpdateTransition(float dt_s) {
  const auto& actual = feedback().angles;
  const float goal = PostureAngle();
  transition_command_[0] = target_.yaw_rad;
  if (pitch2_transition_control_) {
    // 外部视觉控制 pitch2 时，两俯仰轴并行移动；pitch1 到位并稳定后进入工作态。
    // Vision owns pitch2 during posture changes; move both pitch joints
    // concurrently instead of waiting for leveling and settling.
    transition_command_[1] = Approach(transition_command_[1], goal,
                                        config_.transition_joint_speed_rad_s * dt_s);
    transition_command_[2] = Approach(transition_command_[2], target_.pitch2_rad,
                                      config_.transition_joint_speed_rad_s * dt_s);
    const bool at_posture = std::fabs(actual[1] - goal) <= config_.position_tolerance_rad;
    settled_s_ = at_posture ? settled_s_ + dt_s : 0.0f;
    if (settled_s_ >= config_.settle_time_s) {
      target_.pitch1_rad = goal;
      transition_command_[1] = goal;
      stage_ = Stage::kWorking;
    }
    return joints_.WriteOutput(transition_command_);
  }
  if (stage_ == Stage::kLeveling) {
    // Hold pitch1 until the head has returned to horizontal before work motion.
    transition_command_[2] = Approach(transition_command_[2], actual[1],
                                        config_.transition_joint_speed_rad_s * dt_s);
    settled_s_ = IsLevel() ? settled_s_ + dt_s : 0.0f;
    if (settled_s_ >= config_.settle_time_s) {
      stage_ = Stage::kMoving;
      settled_s_ = 0.0f;
    }
  } else if (stage_ == Stage::kMoving) {
    // After initial leveling, both joints move directly to the posture angle
    // at the same target speed, independent of head angle and motor lag.
    for (size_t i = 1; i < 3; ++i)
      transition_command_[i] = Approach(transition_command_[i], goal,
                                         config_.transition_joint_speed_rad_s * dt_s);
    if (std::fabs(transition_command_[1] - goal) < 1.0e-6f &&
        std::fabs(transition_command_[2] - goal) < 1.0e-6f) {
      stage_ = Stage::kSettling;
      settled_s_ = 0.0f;
    }
  } else if (stage_ == Stage::kSettling) {
    const bool at_posture = std::fabs(actual[1] - goal) <= config_.position_tolerance_rad &&
        std::fabs(actual[2] - goal) <= config_.position_tolerance_rad;
    settled_s_ = at_posture ? settled_s_ + dt_s : 0.0f;
    if (settled_s_ >= config_.settle_time_s) {
      // Discard pitch2 targets received while transitioning. Manual control
      // resumes from the level angle, without replaying accumulated stick input.
      target_.pitch1_rad = goal;
      target_.pitch2_rad = goal;
      transition_command_[1] = transition_command_[2] = goal;
      stage_ = Stage::kWorking;
    }
  }
  return joints_.WriteOutput(transition_command_);
}
}  // namespace mr::module::gimbal
