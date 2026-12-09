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
  AxisGroup() = default;
  AxisGroup(const AxisGroup&) = delete;
  AxisGroup& operator=(const AxisGroup&) = delete;

  Status Register(const AxisConfig<AxisCount>& config) {
    if (lifecycle_ != Lifecycle::kUninitialized) return Status::kInvalidState;
    for (std::size_t i = 0; i < AxisCount; ++i) {
      if (!config.axes[i] || !Finite(config.gains[i].kp) || !Finite(config.gains[i].kd) ||
          config.gains[i].kp < 0.0f || config.gains[i].kd < 0.0f ||
          !Finite(config.limits[i].min_rad) || !Finite(config.limits[i].max_rad) ||
          config.limits[i].min_rad >= config.limits[i].max_rad)
        return Status::kInvalidConfiguration;
      for (std::size_t j = 0; j < i; ++j)
        if (config.axes[i] == config.axes[j]) return Status::kInvalidConfiguration;
    }
    config_ = config;
    for (auto* axis : config_.axes) {
      const int8_t result = axis->Register();
      // Include the failing axis in cleanup; Register() may have partially
      // installed its bus endpoint before returning an error.
      ++registered_count_;
      if (result != DEVICE_OK) return Fault(Status::kDeviceError, result);
    }
    registration_complete_ = true;
    lifecycle_ = Lifecycle::kReady;
    return Status::kOk;
  }

  Status Enable() {
    if (lifecycle_ != Lifecycle::kReady) return Status::kInvalidState;
    const Status result = ReadFeedback();
    if (result != Status::kOk) return result;
    for (auto* axis : config_.axes) {
      const int8_t next = axis->Enable();
      if (next != DEVICE_OK) return Fault(Status::kDeviceError, next);
    }
    command_ = ClampAngles(feedback_.angles);
    lifecycle_ = Lifecycle::kEnabled;
    return Status::kOk;
  }

  Status Disable() {
    if (lifecycle_ == Lifecycle::kUninitialized) return Status::kInvalidState;
    ClearPending();
    feedback_.valid = false;
    command_ = {};
    last_relax_error_ = Relax();
    if (last_relax_error_ != DEVICE_OK)
      return Fault(Status::kDeviceError, last_relax_error_);
    // Failed partial registration cannot be promoted to a usable mechanism.
    if (!registration_complete_) return Status::kInvalidState;
    lifecycle_ = Lifecycle::kReady;
    return Status::kOk;
  }

  bool AreFinite(const Angles& angles) const {
    for (float angle : angles) if (!Finite(angle)) return false;
    return true;
  }

  Angles ClampAngles(Angles angles) const {
    for (std::size_t i = 0; i < AxisCount; ++i)
      angles[i] = std::clamp(angles[i], config_.limits[i].min_rad, config_.limits[i].max_rad);
    return angles;
  }

  Status BeginUpdate(float dt_s) {
    if (lifecycle_ != Lifecycle::kEnabled) return Status::kInvalidState;
    if (!Finite(dt_s) || dt_s < 1.0e-6f || dt_s > 0.1f)
      return Fault(Status::kInvalidArgument, DEVICE_ERR);
    return ReadFeedback(true);
  }

  // Stage every axis target before committing any axis. A bus failure can
  // still leave a partial multi-axis transmission; Fault() then clears and
  // relaxes all registered axes.
  Status WriteOutput(const Angles& target, const Angles& velocity = {}) {
    if (lifecycle_ != Lifecycle::kEnabled || !feedback_.valid) return Status::kInvalidState;
    if (!AreFinite(target) || !AreFinite(velocity))
      return Fault(Status::kInvalidArgument, DEVICE_ERR);
    // Software limits constrain commands; crossing a limit does not relax motors.
    const auto bounded = ClampAngles(target);
    for (std::size_t i = 0; i < AxisCount; ++i) {
      const auto& gains = config_.gains[i];
      float target_velocity = velocity[i];
      if ((bounded[i] <= config_.limits[i].min_rad && target_velocity < 0.0f) ||
          (bounded[i] >= config_.limits[i].max_rad && target_velocity > 0.0f))
        target_velocity = 0.0f;
      const int8_t result = config_.axes[i]->SetMIT(
          bounded[i], target_velocity, gains.kp, gains.kd, 0.0f);
      if (result != DEVICE_OK) return Fault(Status::kDeviceError, result);
    }
    for (auto* axis : config_.axes) {
      const int8_t result = axis->CommitCommand();
      if (result != DEVICE_OK) return Fault(Status::kDeviceError, result);
    }
    command_ = bounded;
    feedback_.valid = false;
    return Status::kOk;
  }

  Lifecycle lifecycle() const { return lifecycle_; }
  const AxisFeedback<AxisCount>& feedback() const { return feedback_; }
  const Angles& command() const { return command_; }
  int8_t last_device_error() const { return last_device_error_; }
  int8_t last_relax_error() const { return last_relax_error_; }

 private:
  static bool Finite(float value) { return component::math::is_finite_scalar(value); }

  Status ReadFeedback(bool require_enabled = false) {
    feedback_ = {};
    for (std::size_t i = 0; i < AxisCount; ++i) {
      const int8_t result = config_.axes[i]->Update();
      const auto state = config_.axes[i]->GetState();
      feedback_.axes[i] = state;
      if (result != DEVICE_OK || !state.online || !state.feedback_valid ||
          !state.position_valid || state.protocol_fault ||
          (require_enabled && state.protocol_state != mr::motor::MotorProtocolState::Enabled) ||
          !Finite(state.position_rad) || !Finite(state.velocity_rad_s) ||
          !Finite(state.torque_nm))
        return Fault(Status::kInvalidFeedback, result == DEVICE_OK ? DEVICE_ERR : result);
      feedback_.angles[i] = state.position_rad;
    }
    feedback_.valid = true;
    return Status::kOk;
  }

  void ClearPending() {
    for (std::size_t i = 0; i < registered_count_; ++i)
      config_.axes[i]->ClearPendingCommand();
  }

  int8_t Relax() {
    int8_t result = DEVICE_OK;
    for (std::size_t i = 0; i < registered_count_; ++i) {
      const int8_t next = config_.axes[i]->Relax();
      if (result == DEVICE_OK) result = next;
    }
    return result;
  }

  // Keep the original failure status while attempting best-effort cleanup.
  Status Fault(Status status, int8_t error) {
    lifecycle_ = Lifecycle::kFault;
    last_device_error_ = error;
    feedback_.valid = false;
    ClearPending();
    last_relax_error_ = Relax();
    return status;
  }

  AxisConfig<AxisCount> config_{};
  AxisFeedback<AxisCount> feedback_{};
  Angles command_{};
  Lifecycle lifecycle_ = Lifecycle::kUninitialized;
  std::size_t registered_count_ = 0;
  bool registration_complete_ = false;
  int8_t last_device_error_ = DEVICE_OK;
  int8_t last_relax_error_ = DEVICE_OK;
};

}  // namespace mr::module::gimbal::detail
