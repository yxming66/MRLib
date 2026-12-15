#pragma once

#include "device/device.h"
#include "module/gimbal/types.hpp"
#include <algorithm>

namespace mr::module::gimbal::detail {

// Shared motor lifecycle, feedback validation, limit enforcement and MIT output.
// Concrete gimbals own all posture modes and target semantics.
template <std::size_t AxisCount>
class AxisGroup final {
 public:
  using Angles = std::array<float, AxisCount>;
  using Command = AxisCommand<AxisCount>;
  AxisGroup() = default;
  AxisGroup(const AxisGroup&) = delete;
  AxisGroup& operator=(const AxisGroup&) = delete;

  Status Register(const AxisConfig<AxisCount>& config) {
    if (lifecycle_ != Lifecycle::kUninitialized) return Status::kInvalidState;
    for (std::size_t i = 0; i < AxisCount; ++i) {
      if (!config.axes[i] || !Finite(config.gains[i].kp) || !Finite(config.gains[i].kd) ||
          config.gains[i].kp < 0.0f || config.gains[i].kd < 0.0f)
        return Status::kInvalidConfiguration;
      const auto& limits = config.limits[i];
      if (!limits.cyclic &&
          (!Finite(limits.min_rad) || !Finite(limits.max_rad) ||
           limits.min_rad >= limits.max_rad))
        return Status::kInvalidConfiguration;
      for (std::size_t j = 0; j < i; ++j)
        if (config.axes[i] == config.axes[j]) return Status::kInvalidConfiguration;
    }
    config_ = config;
    bool any_registered = false;
    for (std::size_t i = 0; i < AxisCount; ++i) {
      const int8_t result = config_.axes[i]->Register();
      if (result == DEVICE_OK) {
        registered_[i] = true;
        ++registered_count_;
        any_registered = true;
      } else if (!config_.continue_on_axis_failure) {
        registered_[i] = true;  // Register may have partially claimed the failed device.
        ++registered_count_;
        return Fault(Status::kDeviceError, result);
      }
    }
    registration_complete_ = registered_count_ == AxisCount;
    if (!any_registered && !config_.continue_on_axis_failure) return Fault(Status::kDeviceError, DEVICE_ERR);
    lifecycle_ = Lifecycle::kReady;
    return Status::kOk;
  }

  Status Enable() {
    if (lifecycle_ != Lifecycle::kReady && lifecycle_ != Lifecycle::kEnabled)
      return Status::kInvalidState;
    const Status result = ReadFeedback();
    if (result != Status::kOk && !config_.continue_on_axis_failure) return result;
    for (std::size_t i = 0; i < AxisCount; ++i) {
      if (!registered_[i] || !axis_feedback_valid_[i]) continue;
      if (config_.axes[i]->Enable() == DEVICE_OK) enabled_[i] = true;
      else HandleAxisFailure(i);
    }
    command_ = {};
    command_.position_rad = ClampAngles(feedback_.angles);
    lifecycle_ = Lifecycle::kEnabled;
    return Status::kOk;
  }

  Status Disable() {
    if (lifecycle_ == Lifecycle::kUninitialized) return Status::kInvalidState;
    ClearPending();
    feedback_.valid = false;
    command_ = {};
    last_relax_error_ = Relax();
    if (last_relax_error_ != DEVICE_OK && !config_.continue_on_axis_failure)
      return Fault(Status::kDeviceError, last_relax_error_);
    if (!registration_complete_ && !config_.continue_on_axis_failure)
      return Status::kInvalidState;
    lifecycle_ = Lifecycle::kReady;
    return Status::kOk;
  }

  bool AreFinite(const Angles& angles) const {
    for (float angle : angles) if (!Finite(angle)) return false;
    return true;
  }

  Angles ClampAngles(Angles angles) const {
    for (std::size_t i = 0; i < AxisCount; ++i)
      if (!config_.limits[i].cyclic)
        angles[i] = std::clamp(angles[i], config_.limits[i].min_rad, config_.limits[i].max_rad);
    return angles;
  }

  Status BeginUpdate(float dt_s) {
    if (lifecycle_ != Lifecycle::kEnabled) return Status::kInvalidState;
    if (!Finite(dt_s) || dt_s < 1.0e-6f || dt_s > 0.1f)
      return Fault(Status::kInvalidArgument, DEVICE_ERR);
    return ReadFeedback(true);
  }

  Status WriteOutput(const Angles& target, const Angles& velocity = {},
                     const Angles& acceleration = {}) {
    if (lifecycle_ != Lifecycle::kEnabled) return Status::kInvalidState;
    if (!AreFinite(target) || !AreFinite(velocity) || !AreFinite(acceleration))
      return Fault(Status::kInvalidArgument, DEVICE_ERR);
    Angles bounded = ClampAngles(target);
    for (std::size_t i = 0; i < AxisCount; ++i) {
      if (!config_.limits[i].cyclic || !axis_feedback_valid_[i] ||
          !Finite(feedback_.angles[i]))
        continue;
      bounded[i] = feedback_.angles[i] +
          component::math::angle_error(target[i], feedback_.angles[i]);
    }
    Angles applied_velocity = velocity;
    if (!config_.continue_on_axis_failure) {
      for (std::size_t i = 0; i < AxisCount; ++i) {
        const auto& gains = config_.gains[i];
        float& target_velocity = applied_velocity[i];
        if (!config_.limits[i].cyclic &&
            ((bounded[i] <= config_.limits[i].min_rad && target_velocity < 0.0f) ||
             (bounded[i] >= config_.limits[i].max_rad && target_velocity > 0.0f)))
          target_velocity = 0.0f;
        const int8_t result = config_.axes[i]->SetMIT(
            bounded[i], target_velocity, gains.kp, gains.kd, 0.0f);
        if (result != DEVICE_OK) return Fault(Status::kDeviceError, result);
      }
      for (auto* axis : config_.axes) {
        const int8_t result = axis->CommitCommand();
        if (result != DEVICE_OK) return Fault(Status::kDeviceError, result);
      }
      command_.position_rad = bounded;
      command_.velocity_rad_s = applied_velocity;
      command_.acceleration_rad_s2 = acceleration;
      feedback_.valid = false;
      return Status::kOk;
    }
    bool any_output = false;
    for (std::size_t i = 0; i < AxisCount; ++i) {
      if (!registered_[i] || !enabled_[i] || !axis_feedback_valid_[i]) continue;
      const auto& gains = config_.gains[i];
      float& target_velocity = applied_velocity[i];
      if (!config_.limits[i].cyclic &&
          ((bounded[i] <= config_.limits[i].min_rad && target_velocity < 0.0f) ||
           (bounded[i] >= config_.limits[i].max_rad && target_velocity > 0.0f)))
        target_velocity = 0.0f;
      const int8_t result = config_.axes[i]->SetMIT(
          bounded[i], target_velocity, gains.kp, gains.kd, 0.0f);
      if (result != DEVICE_OK) {
        if (!config_.continue_on_axis_failure) return Fault(Status::kDeviceError, result);
        HandleAxisFailure(i);
        continue;
      }
      const int8_t commit_result = config_.axes[i]->CommitCommand();
      if (commit_result != DEVICE_OK) {
        if (!config_.continue_on_axis_failure) return Fault(Status::kDeviceError, commit_result);
        HandleAxisFailure(i);
        continue;
      }
      any_output = true;
    }
    command_.position_rad = bounded;
    command_.velocity_rad_s = applied_velocity;
    command_.acceleration_rad_s2 = acceleration;
    feedback_.valid = any_output || config_.continue_on_axis_failure;
    return Status::kOk;
  }

  Lifecycle lifecycle() const { return lifecycle_; }
  const AxisFeedback<AxisCount>& feedback() const { return feedback_; }
  const Command& command() const { return command_; }
  int8_t last_device_error() const { return last_device_error_; }
  int8_t last_relax_error() const { return last_relax_error_; }

 private:
  static bool Finite(float value) { return component::math::is_finite_scalar(value); }

  void HandleAxisFailure(std::size_t index) {
    axis_feedback_valid_[index] = false;
    enabled_[index] = false;
    config_.axes[index]->ClearPendingCommand();
    if (config_.continue_on_axis_failure) {
      // Keep an isolated DM motor's response stream alive without applying torque.
      if (config_.axes[index]->SetMIT(0.0f, 0.0f, 0.0f, 0.0f, 0.0f) == DEVICE_OK)
        (void)config_.axes[index]->CommitCommand();
    } else {
      (void)config_.axes[index]->Relax();
    }
  }

  Status ReadFeedback(bool require_enabled = false) {
    feedback_ = {};
    bool any_valid = false;
    for (std::size_t i = 0; i < AxisCount; ++i) {
      if (!registered_[i]) continue;
      const int8_t result = config_.axes[i]->Update();
      const auto state = config_.axes[i]->GetState();
      feedback_.axes[i] = state;
      const bool valid_feedback = result == DEVICE_OK && state.online && state.feedback_valid &&
          state.position_valid && !state.protocol_fault && Finite(state.position_rad) &&
          Finite(state.velocity_rad_s) && Finite(state.torque_nm);
      bool valid = valid_feedback;
      bool awaiting_enable_ack = false;
      if (valid && require_enabled &&
          state.protocol_state != mr::motor::MotorProtocolState::Enabled) {
        if (config_.axes[i]->Enable() == DEVICE_OK) {
          enabled_[i] = true;
          awaiting_enable_ack = true;
        } else {
          HandleAxisFailure(i);
        }
        valid = false;  // Wait for the enable acknowledgement before using this axis.
      }
      axis_feedback_valid_[i] = valid;
      if (!valid) {
        if (!config_.continue_on_axis_failure)
          return Fault(Status::kInvalidFeedback, result == DEVICE_OK ? DEVICE_ERR : result);
        if (!awaiting_enable_ack) HandleAxisFailure(i);
        continue;
      }
      if (!enabled_[i] && lifecycle_ == Lifecycle::kEnabled) {
        if (config_.axes[i]->Enable() == DEVICE_OK) enabled_[i] = true;
        else { HandleAxisFailure(i); continue; }
      }
      feedback_.angles[i] = state.position_rad;
      any_valid = true;
    }
    feedback_.valid = any_valid || config_.continue_on_axis_failure;
    return config_.continue_on_axis_failure || any_valid
        ? Status::kOk : Fault(Status::kInvalidFeedback, DEVICE_ERR);
  }

  void ClearPending() {
    for (std::size_t i = 0; i < AxisCount; ++i)
      if (registered_[i]) config_.axes[i]->ClearPendingCommand();
  }

  int8_t Relax() {
    int8_t result = DEVICE_OK;
    for (std::size_t i = 0; i < AxisCount; ++i) {
      if (!registered_[i]) continue;
      const int8_t next = config_.axes[i]->Relax();
      enabled_[i] = false;
      if (result == DEVICE_OK) result = next;
    }
    return result;
  }

  Status Fault(Status status, int8_t error) {
    lifecycle_ = Lifecycle::kFault;
    last_device_error_ = error;
    feedback_.valid = false;
    ClearPending();
    last_relax_error_ = Relax();
    return status;
  }

  // 轴增益、限位、电机实例和逐轴故障隔离策略。
  AxisConfig<AxisCount> config_{};
  // 最近一次采集到的电机状态和各轴角度。
  AxisFeedback<AxisCount> feedback_{};
  // 最近一次写出的目标位置、速度与加速度。
  Command command_{};
  // 当前轴组的注册、使能或故障生命周期状态。
  Lifecycle lifecycle_ = Lifecycle::kUninitialized;
  // 每根轴分别记录注册、使能和反馈是否有效。
  std::array<bool, AxisCount> registered_{};
  std::array<bool, AxisCount> enabled_{};
  std::array<bool, AxisCount> axis_feedback_valid_{};
  // 已注册轴数量及全部轴是否都完成注册。
  std::size_t registered_count_ = 0;
  bool registration_complete_ = false;
  // 最近一次设备调用和释放输出时返回的错误码。
  int8_t last_device_error_ = DEVICE_OK;
  int8_t last_relax_error_ = DEVICE_OK;
};

}  // namespace mr::module::gimbal::detail
