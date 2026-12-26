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
  static_assert(AxisCount > 0 && AxisCount < 32);
  static constexpr uint32_t kAll = (1u << AxisCount) - 1u;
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
    for (std::size_t i = 0; i < AxisCount; ++i) {
      const int8_t result = config_.axes[i]->Register();
      if (result == DEVICE_OK) {
        registered_[i] = true;
        feedback_.health.registered_mask |= 1u << i;
        ++registered_count_;
      } else if (!config_.continue_on_axis_failure) {
        // 注册失败可能来自 CAN 地址冲突，不能向未取得所有权的轴发失能帧。
        return AxisFault(i, Status::kDeviceError, result);
      }
    }
    feedback_.health.fault_mask = kAll & ~feedback_.health.registered_mask;
    if (!registered_count_) return Fault(Status::kDeviceError, DEVICE_ERR);
    lifecycle_ = Lifecycle::kReady;
    return Status::kOk;
  }

  // Ready 状态只采样，允许项目显式请求应答帧，永不自动使能。
  Status PollFeedback(bool allow_probe) {
    if (lifecycle_ != Lifecycle::kReady) return Status::kInvalidState;
    return ReadFeedback(false, true, allow_probe);
  }

  Status Enable() {
    if (lifecycle_ != Lifecycle::kReady && lifecycle_ != Lifecycle::kEnabled)
      return Status::kInvalidState;
    const Status result = ReadFeedback();
    if (result != Status::kOk) return result;
    for (std::size_t i = 0; i < AxisCount; ++i) {
      if (!registered_[i] || !(feedback_.health.valid_mask & (1u << i))) continue;
      const auto ret = config_.axes[i]->Enable();
      if (ret == DEVICE_OK) enabled_[i] = true;
      else if (!config_.continue_on_axis_failure) return AxisFault(i, Status::kDeviceError, ret);
      else HandleAxisFailure(i, ret);
    }
    command_ = {};
    command_.position_rad = ClampAngles(feedback_.angles);
    lifecycle_ = Lifecycle::kEnabled;
    return Status::kOk;
  }

  Status Disable() {
    if (lifecycle_ == Lifecycle::kUninitialized) return Status::kInvalidState;
    ClearPending();
    feedback_ = {};
    waiting_mask_ = recovered_mask_ = 0;
    feedback_.health.registered_mask = RegisteredMask();
    command_ = {};
    // Fault 已经撤销输出。应用回到 Ready 时只重试上次未成功的停机操作。
    if (lifecycle_ != Lifecycle::kFault || last_relax_error_ != DEVICE_OK)
      last_relax_error_ = Relax();
    if (last_relax_error_ != DEVICE_OK) {
      lifecycle_ = Lifecycle::kFault;
      return Status::kDeviceError;
    }
    if (!registered_count_ || (registered_count_ != AxisCount && !config_.continue_on_axis_failure))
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
      if (!config_.limits[i].cyclic || !(feedback_.health.valid_mask & (1u << i)) ||
          !Finite(feedback_.angles[i]))
        continue;
      bounded[i] = feedback_.angles[i] +
          component::math::angle_error(target[i], feedback_.angles[i]);
    }
    // 先准备全部可用轴，再统一提交。严格模式下任一准备失败都不会写出部分目标。
    auto& health = feedback_.health;
    if (!config_.continue_on_axis_failure && !health.ready(kAll)) return Status::kOk;
    Command next{bounded, velocity, acceleration};
    uint32_t staged = 0;
    for (std::size_t i = 0; i < AxisCount; ++i) {
      const uint32_t bit = 1u << i;
      if (!health.ready(bit)) continue;
      const auto& limits = config_.limits[i];
      float& rate = next.velocity_rad_s[i];
      if (!limits.cyclic && ((bounded[i] <= limits.min_rad && rate < 0.0f) ||
                            (bounded[i] >= limits.max_rad && rate > 0.0f))) rate = 0;
      const auto& gains = config_.gains[i];
      const bool local = config_.torque_control != nullptr &&
          (config_.torque_control_mask & bit) != 0;
      const float torque = local ? config_.torque_control(config_.control_context, i,
          component::math::angle_error(bounded[i], feedback_.angles[i]),
          feedback_.axes[i]) : 0.0f;
      const int8_t result = !Finite(torque) ? DEVICE_ERR : config_.axes[i]->SetMIT(
          local ? 0.0f : bounded[i], rate, local ? 0.0f : gains.kp, gains.kd, torque);
      if (result == DEVICE_OK) staged |= bit;
      else if (!config_.continue_on_axis_failure) return AxisFault(i, Status::kDeviceError, result);
      else HandleAxisFailure(i, result);
    }
    for (std::size_t i = 0; i < AxisCount; ++i) {
      const uint32_t bit = 1u << i;
      if (!(staged & bit)) continue;
      const auto result = config_.axes[i]->CommitCommand();
      if (result == DEVICE_OK) {
        health.submitted_mask |= bit;
        command_.position_rad[i] = next.position_rad[i];
        command_.velocity_rad_s[i] = next.velocity_rad_s[i];
        command_.acceleration_rad_s2[i] = next.acceleration_rad_s2[i];
      } else if (!config_.continue_on_axis_failure) return AxisFault(i, Status::kDeviceError, result);
      else HandleAxisFailure(i, result);
    }
    return Status::kOk;
  }

  uint32_t recovered_mask() const { return recovered_mask_; }
  Lifecycle lifecycle() const { return lifecycle_; }
  const AxisFeedback<AxisCount>& feedback() const { return feedback_; }
  const Command& command() const { return command_; }
  int8_t last_device_error() const { return last_device_error_; }
  int8_t last_relax_error() const { return last_relax_error_; }

 private:
  static bool Finite(float value) { return component::math::is_finite_scalar(value); }

  uint32_t RegisteredMask() const {
    uint32_t mask = 0;
    for (std::size_t i = 0; i < AxisCount; ++i)
      if (registered_[i]) mask |= 1u << i;
    return mask;
  }

  Status AxisFault(std::size_t i, Status status, int8_t error) {
    feedback_.health.fault_mask |= 1u << i;
    return Fault(status, error);
  }

  void HandleAxisFailure(std::size_t i, int8_t error) {
    last_device_error_ = error;
    feedback_.health.fault_mask |= 1u << i;
    feedback_.health.enabled_mask &= ~(1u << i);
    enabled_[i] = false;
    auto& motor = *config_.axes[i];
    motor.ClearPendingCommand();
    Probe(i);
  }

  void Probe(std::size_t i) {
    const auto result = config_.axes[i]->ProbeFeedback();
    if (result != DEVICE_OK && result != DEVICE_ERR_UNSUPPORTED) {
      last_device_error_ = result;
      feedback_.health.fault_mask |= 1u << i;
    }
  }

  Status ReadFeedback(bool require_enabled = false, bool polling = false, bool allow_probe = false) {
    const auto previous_faults = feedback_.health.fault_mask | waiting_mask_;
    waiting_mask_ = recovered_mask_ = 0;
    feedback_ = {};
    auto& health = feedback_.health;
    health.registered_mask = RegisteredMask();
    health.fault_mask = kAll & ~health.registered_mask;
    int8_t first_error = DEVICE_OK;
    // 先采完整组再决定是否允许使能，避免首轴故障掩盖后续轴的实际状态。
    for (std::size_t i = 0; i < AxisCount; ++i) {
      if (!registered_[i]) continue;
      const uint32_t bit = 1u << i;
      auto& motor = *config_.axes[i];
      const auto result = motor.Update();
      feedback_.axes[i] = motor.GetState();
      const auto& state = feedback_.axes[i];
      if (polling && allow_probe) Probe(i);
      if (state.online) health.online_mask |= bit;
      const bool valid = result == DEVICE_OK && state.online && state.feedback_valid &&
          state.position_valid && !state.protocol_fault && !state.temperature_limit_latched &&
          Finite(state.position_rad) && Finite(state.velocity_rad_s) && Finite(state.torque_nm);
      if (!valid) {
        const auto error = static_cast<int8_t>(result == DEVICE_OK ? DEVICE_ERR : result);
        if (first_error == DEVICE_OK) first_error = error;
        health.fault_mask |= bit;
        if (!polling && config_.continue_on_axis_failure) HandleAxisFailure(i, error);
        continue;
      }
      health.valid_mask |= bit;
      feedback_.angles[i] = state.position_rad;
    }
    feedback_.valid = health.valid_mask == kAll;
    if (polling) return feedback_.valid ? Status::kOk : Status::kInvalidFeedback;
    if (!feedback_.valid && !config_.continue_on_axis_failure)
      return Fault(Status::kInvalidFeedback, first_error);
    if (!require_enabled) return Status::kOk;
    const Status status = ConfirmEnable();
    recovered_mask_ = previous_faults & health.enabled_mask;
    return status;
  }

  Status ConfirmEnable() {
    auto& health = feedback_.health;
    for (std::size_t i = 0; i < AxisCount; ++i) {
      const uint32_t bit = 1u << i;
      if (!(health.valid_mask & bit)) continue;
      const bool confirmed = feedback_.axes[i].protocol_state == motor::MotorProtocolState::Enabled;
      if (!enabled_[i] || !confirmed) {
        const auto ret = config_.axes[i]->Enable();
        if (ret != DEVICE_OK) {
          if (!config_.continue_on_axis_failure) return AxisFault(i, Status::kDeviceError, ret);
          HandleAxisFailure(i, ret);
          continue;
        }
        enabled_[i] = true;
      }
      if (confirmed) health.enabled_mask |= bit;
      else waiting_mask_ |= bit;
    }
    // 严格模式等待整组时没有控制帧。已确认的应答式电机也需要维持反馈。
    if (waiting_mask_) {
      const auto probe_mask = config_.continue_on_axis_failure ? waiting_mask_ : kAll;
      for (std::size_t i = 0; i < AxisCount; ++i)
        if (probe_mask & (1u << i)) Probe(i);
    }
    return Status::kOk;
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
      if (next != DEVICE_OK) feedback_.health.fault_mask |= 1u << i;
      if (result == DEVICE_OK) result = next;
    }
    return result;
  }

  Status Fault(Status status, int8_t error) {
    lifecycle_ = Lifecycle::kFault;
    last_device_error_ = error;
    feedback_.health.enabled_mask = 0;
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
  uint32_t waiting_mask_ = 0;    // 已请求使能但尚无回执。
  uint32_t recovered_mask_ = 0;  // 本周期重新上线，需要重新捕获目标。
  // 已注册轴数量；区分无可用设备和允许降级的部分注册。
  std::size_t registered_count_ = 0;
  // 最近一次设备调用和释放输出时返回的错误码。
  int8_t last_device_error_ = DEVICE_OK;
  int8_t last_relax_error_ = DEVICE_OK;
};

}  // namespace mr::module::gimbal::detail
