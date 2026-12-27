#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cmath>

#include "component/controller/pid.hpp"
#include "component/math/scalar.hpp"
#include "device/device.h"
#include "device/motor/core/motor_interface.hpp"
#include "module/actuator_health.hpp"
#include "module/chassis/chassis_feedback.hpp"
#include "module/chassis/wheel_strategies.hpp"
#include "robotics/chassis/chassis_kinematics.hpp"

namespace mr::module::chassis {

enum class ChassisStatus : uint8_t {
  kOk = 0,
  kInvalidArgument,
  kInvalidState,
  kInvalidConfiguration,
  kDeviceError,
  kInvalidFeedback,
  kNoFreshFeedback,
  kKinematicsError,
};

enum class ChassisState : uint8_t {
  kUnregistered = 0,
  kRegistered,
  kEnabled,
  kFault,
};

struct ChassisVelocityLimit {
  float vx_mps = 0.0f;
  float vy_mps = 0.0f;
  float wz_rad_s = 0.0f;
};

struct ChassisConfig {
  mr::robotics::chassis::ChassisKinematicsConfig kinematics{};
  ChassisVelocityLimit max_body_velocity{};
  float max_wheel_speed_mps = 0.0f;
  std::array<float, mr::robotics::chassis::ChassisKinematics::kWheelCount> wheel_radius_m{};
  mr::comp::cntlr::pid_config wheel_velocity_pid{};
  // Zero disables reference slew limiting. Units are wheel linear speed/s.
  float wheel_acceleration_limit_mps2 = 0.0f;
  WheelPositionHoldConfig wheel_position_hold{};
  uint32_t feedback_timeout_ms = 20U;
  // Continue when one wheel cannot register, enable, report feedback, or accept
  // output. That wheel is commanded to zero where possible; healthy wheels keep running.
  bool continue_on_wheel_feedback_loss = false;
  // 可选：在读取反馈后取时，避免任务抢占使新帧时间晚于采样前的 now_ms。
  uint32_t (*feedback_clock_ms)() = nullptr;
};

struct ChassisFeedback {
  mr::robotics::chassis::PlanarVelocity body_velocity{};
  std::array<ChassisWheelFeedback,
             mr::robotics::chassis::ChassisKinematics::kWheelCount> wheels{};
  bool valid = false;  // 所有轮速均为有效测量；降级估计另查 substituted_mask。
  uint32_t substituted_mask = 0;  // 旧轮速或无历史时的零值参与正解。
  ActuatorHealth health{};
};

struct ChassisOutput {
  mr::robotics::chassis::WheelSpeeds wheel_speed_ref_mps{};
  std::array<float, mr::robotics::chassis::ChassisKinematics::kWheelCount>
      wheel_output_torque_nm{};
  bool valid = false;
};

/**
 * Generic four-wheel velocity-control module.
 *
 * Register selects a robotics kinematics model, wheel geometry and wheel radii,
 * then binds caller-owned motors directly. UpdateFeedback receives the caller's monotonic millisecond clock,
 * which must use the same epoch as the wheel bus timestamps. The update sequence
 * is UpdateFeedback -> SetCommand -> Step ->
 * CommitOutput. No model selection is embedded in a task or board adapter.
 */
class Chassis final {
 public:
  static constexpr std::size_t kWheelCount =
      mr::robotics::chassis::ChassisKinematics::kWheelCount;

  ChassisStatus Register(
      const ChassisConfig& config,
      const std::array<mr::motor::IMotor*, kWheelCount>& motors) {
    if (state_ == ChassisState::kFault ||
        (state_ == ChassisState::kRegistered && registered_motors_ < kWheelCount)) {
      ResetControlState();
      state_ = ChassisState::kUnregistered;
    }
    if (state_ != ChassisState::kUnregistered) {
      return ChassisStatus::kInvalidState;
    }
    if (!IsValidConfig(config)) {
      return ChassisStatus::kInvalidConfiguration;
    }
    for (std::size_t index = 0; index < kWheelCount; ++index) {
      if (motors[index] == nullptr) return ChassisStatus::kInvalidArgument;
      for (std::size_t previous = 0; previous < index; ++previous)
        if (motors[index] == motors[previous]) return ChassisStatus::kInvalidArgument;
    }
    if (!kinematics_.Configure(config.kinematics)) {
      return ChassisStatus::kKinematicsError;
    }

    config_ = config;
    motors_ = motors;
    registered_motors_ = 0U;
    motor_registered_ = {};
    ResetControlState();
    motor_enabled_ = {};
    for (auto& controller : wheel_velocity_pid_) {
      if (!controller.Configure(config_.wheel_velocity_pid)) {
        return ChassisStatus::kInvalidConfiguration;
      }
    }
    wheel_speed_planner_.Configure(config_.wheel_acceleration_limit_mps2);
    if (!wheel_position_hold_.Configure(config_.wheel_position_hold)) {
      return ChassisStatus::kInvalidConfiguration;
    }

    bool any_registered = false;
    for (std::size_t index = 0; index < kWheelCount; ++index) {
      const int8_t result = motors_[index]->Register();
      if (result == 0) {
        motor_registered_[index] = true;
        feedback_.health.registered_mask |= 1u << index;
        any_registered = true;
        ++registered_motors_;
      } else if (!config_.continue_on_wheel_feedback_loss) {
        EnterFault(1u << index);
        return ChassisStatus::kDeviceError;
      }
    }
    feedback_.health.fault_mask = kAll & ~feedback_.health.registered_mask;
    if (!any_registered) return ChassisStatus::kDeviceError;
    state_ = ChassisState::kRegistered;
    return ChassisStatus::kOk;
  }

  ChassisStatus Enable() {
    if (state_ != ChassisState::kRegistered) return ChassisStatus::kInvalidState;
    bool any_enabled = false;
    for (std::size_t index = 0; index < kWheelCount; ++index) {
      if (!motor_registered_[index]) continue;
      if (motors_[index]->Enable() == 0) {
        motor_enabled_[index] = true;
        feedback_.health.enabled_mask |= 1u << index;
        any_enabled = true;
      } else if (!config_.continue_on_wheel_feedback_loss) {
        EnterFault(1u << index);
        return ChassisStatus::kDeviceError;
      }
    }
    feedback_.health.fault_mask |= kAll & ~feedback_.health.enabled_mask;
    if (!any_enabled) return ChassisStatus::kDeviceError;
    state_ = ChassisState::kEnabled;
    return ChassisStatus::kOk;
  }

  // Compatibility path for callers that have not yet wired a board clock.
  // It validates the sample but cannot enforce the timestamp timeout.
  ChassisStatus UpdateFeedback() { return UpdateFeedbackInternal(0U, false); }

  ChassisStatus UpdateFeedback(uint32_t now_ms) {
    return UpdateFeedbackInternal(now_ms, true);
  }

 private:
  ChassisStatus UpdateFeedbackInternal(uint32_t now_ms, bool enforce_age) {
    if ((state_ != ChassisState::kEnabled && state_ != ChassisState::kRegistered) ||
        output_pending_) {
      return ChassisStatus::kInvalidState;
    }

    auto& health = feedback_.health;
    health.online_mask = health.valid_mask = health.submitted_mask = 0;
    health.fault_mask = kAll & ~(state_ == ChassisState::kEnabled ? health.enabled_mask : health.registered_mask);
    feedback_.valid = false;
    feedback_.body_velocity = {};
    feedback_.substituted_mask = 0;
    mr::robotics::chassis::WheelSpeeds wheel_speeds{};
    for (std::size_t index = 0; index < kWheelCount; ++index) {
      auto& feedback = feedback_.wheels[index];
      const uint32_t bit = 1u << index;
      if (!motor_registered_[index]) {
        feedback = {};
        feedback.update_result = DEVICE_ERR_NO_DEV;
        feedback_.substituted_mask |= bit;
        continue;
      }
      const int8_t result = motors_[index]->Update();
      const auto state = motors_[index]->GetState();
      if (state.online) health.online_mask |= bit;
      feedback.position_rad = state.position_rad;
      feedback.velocity_rad_s = state.velocity_rad_s;
      feedback.linear_velocity_mps = feedback.velocity_rad_s * config_.wheel_radius_m[index];
      feedback.output_torque_nm = state.torque_nm;
      feedback.temperature_c = state.temperature_c;
      feedback.update_result = result;
      feedback.timestamp_ms = state.last_feedback_tick;
      feedback.sequence = state.feedback_sequence;
      feedback.online = result == 0 && state.online && state.feedback_valid &&
                        state.position_valid && !state.protocol_fault &&
                        !state.temperature_limit_latched;
      if (enforce_age && config_.feedback_clock_ms) now_ms = config_.feedback_clock_ms();
      if (!feedback.online ||
          (enforce_age && now_ms - feedback.timestamp_ms > config_.feedback_timeout_ms) ||
          !mr::component::math::is_finite_scalar(feedback.linear_velocity_mps) ||
          !mr::component::math::is_finite_scalar(feedback.position_rad) ||
          !mr::component::math::is_finite_scalar(feedback.output_torque_nm)) {
        if (config_.continue_on_wheel_feedback_loss) {
          feedback = has_valid_wheel_feedback_[index]
              ? last_valid_wheel_feedback_[index] : ChassisWheelFeedback{};
          feedback.online = false;
          feedback.update_result = result == 0 ? DEVICE_ERR : result;
          feedback_.substituted_mask |= bit;
          health.fault_mask |= bit;
          wheel_speeds[index] = feedback.linear_velocity_mps;
          continue;
        }
        feedback.online = false;
        health.fault_mask |= bit;
        continue;
      }
      health.valid_mask |= bit;
      last_valid_wheel_feedback_[index] = feedback;
      has_valid_wheel_feedback_[index] = true;
      wheel_speeds[index] = feedback.linear_velocity_mps;
    }
    if (!config_.continue_on_wheel_feedback_loss && health.valid_mask != kAll) {
      // 未使能时首帧可能还没到齐。保留诊断并继续等帧，禁止复用上次采样。
      feedback_updated_ = false;
      if (state_ == ChassisState::kEnabled) EnterFault();
      return ChassisStatus::kInvalidFeedback;
    }
    if (!kinematics_.ForwardKinematics(wheel_speeds,
                                      feedback_.body_velocity)) {
      EnterFault();
      return ChassisStatus::kKinematicsError;
    }
    feedback_.valid = health.valid_mask == kAll;
    if (!feedback_.valid) wheel_position_hold_.Reset();
    feedback_updated_ = true;
    return ChassisStatus::kOk;
  }

 public:
  ChassisStatus SetCommand(
      const mr::robotics::chassis::PlanarVelocity& command) {
    if (state_ != ChassisState::kEnabled) {
      return ChassisStatus::kInvalidState;
    }
    if (!mr::robotics::chassis::IsFinite(command)) {
      command_ = {};
      EnterFault();
      return ChassisStatus::kInvalidArgument;
    }

    command_.vx_mps = mr::component::math::clamp_scalar(
        command.vx_mps, -config_.max_body_velocity.vx_mps,
        config_.max_body_velocity.vx_mps);
    command_.vy_mps = mr::component::math::clamp_scalar(
        command.vy_mps, -config_.max_body_velocity.vy_mps,
        config_.max_body_velocity.vy_mps);
    command_.wz_rad_s = mr::component::math::clamp_scalar(
        command.wz_rad_s, -config_.max_body_velocity.wz_rad_s,
        config_.max_body_velocity.wz_rad_s);
    return ChassisStatus::kOk;
  }

  ChassisStatus Step(float dt_s) {
    if (state_ != ChassisState::kEnabled) {
      return ChassisStatus::kInvalidState;
    }
    if (output_pending_) {
      return ChassisStatus::kInvalidState;
    }
    if (!feedback_updated_) {
      return ChassisStatus::kNoFreshFeedback;
    }
    if (!mr::component::math::is_finite_scalar(dt_s) || dt_s < kMinDtS ||
        dt_s > kMaxDtS) {
      EnterFault();
      return ChassisStatus::kInvalidArgument;
    }

    output_ = {};
    const auto plan = PlanWheelSpeeds(dt_s);
    if (plan != ChassisStatus::kOk) {
      EnterFault();
      return plan;
    }
    // 单轮离线只隔离该轮；反馈恢复后持续重试使能，下一拍再恢复力矩输出。
    for (std::size_t index = 0; index < kWheelCount; ++index) {
      if (!motor_registered_[index] || motor_enabled_[index]) continue;
      if (!feedback_.wheels[index].online) continue;
      if (motors_[index]->Enable() == 0) {
        motor_enabled_[index] = true;
        feedback_.health.enabled_mask |= 1u << index;
        feedback_.health.fault_mask &= ~(1u << index);
      }
    }
    std::array<float, kWheelCount> wheel_torques{};
    const bool position_hold = feedback_.valid && wheel_position_hold_.Update(
        feedback_.wheels, IsZeroCommand(command_), dt_s, wheel_torques);
    bool any_wheel_commanded = false;
    for (std::size_t index = 0; index < kWheelCount; ++index) {
      if (!motor_registered_[index] || !motor_enabled_[index]) continue;
      float torque = wheel_torques[index];
      if (!PrepareWheel(index, dt_s, position_hold, torque)) {
        if (!config_.continue_on_wheel_feedback_loss) {
          EnterFault(1u << index);
          return ChassisStatus::kDeviceError;
        }
        IsolateWheel(index);
        continue;
      }
      any_wheel_commanded = true;
      output_.wheel_output_torque_nm[index] = torque;
    }
    if (!any_wheel_commanded) { output_ = {}; return ChassisStatus::kDeviceError; }
    output_.valid = true;
    output_pending_ = true;
    feedback_updated_ = false;
    return ChassisStatus::kOk;
  }

  ChassisStatus CommitOutput() {
    if (state_ != ChassisState::kEnabled || !output_pending_ ||
        !output_.valid) {
      return ChassisStatus::kInvalidState;
    }
    bool any_committed = false;
    for (std::size_t index = 0; index < kWheelCount; ++index) {
      if (!motor_registered_[index] || !motor_enabled_[index]) continue;
      if (motors_[index]->CommitCommand() == 0) {
        any_committed = true;
        feedback_.health.submitted_mask |= 1u << index;
      }
      else if (!config_.continue_on_wheel_feedback_loss) {
        EnterFault(1u << index);
        return ChassisStatus::kDeviceError;
      } else {
        IsolateWheel(index);
      }
    }
    output_pending_ = false;
    return any_committed ? ChassisStatus::kOk : ChassisStatus::kDeviceError;
  }

  ChassisStatus Relax() {
    if (state_ == ChassisState::kUnregistered) {
      return ChassisStatus::kInvalidState;
    }
    const bool success = RelaxRegisteredMotors();
    feedback_.health.enabled_mask = 0;
    // 允许缺轮运行不代表停机失败可以忽略；注册不完整也不能绕过严格模式。
    if (!success || (!registration_complete() && !config_.continue_on_wheel_feedback_loss)) {
      ResetOutputState();
      state_ = ChassisState::kFault;
      return ChassisStatus::kDeviceError;
    }
    ResetControlState();
    state_ = ChassisState::kRegistered;
    return ChassisStatus::kOk;
  }

  ChassisState state() const { return state_; }
  bool registration_complete() const { return registered_motors_ == kWheelCount; }
  mr::robotics::chassis::ChassisModel model() const {
    return kinematics_.model();
  }
  const ChassisFeedback& feedback() const { return feedback_; }
  const ChassisOutput& output() const { return output_; }

 private:
  static constexpr uint32_t kAll = (1u << kWheelCount) - 1u;
  static constexpr float kMinDtS = 1.0e-6f;
  static constexpr float kMaxDtS = 0.1f;

  static bool IsValidWheelRadii(const std::array<float, kWheelCount>& radii) {
    for (float radius : radii)
      if (!mr::component::math::is_positive_scalar(radius)) return false;
    return true;
  }
  static bool IsValidConfig(const ChassisConfig& config) {
    const auto& limit = config.max_body_velocity;
    return mr::component::math::is_finite_scalar(limit.vx_mps) &&
           limit.vx_mps > 0.0f &&
           mr::component::math::is_finite_scalar(limit.vy_mps) &&
           limit.vy_mps > 0.0f &&
           mr::component::math::is_finite_scalar(limit.wz_rad_s) &&
           limit.wz_rad_s > 0.0f &&
           mr::component::math::is_finite_scalar(
               config.max_wheel_speed_mps) &&
           config.max_wheel_speed_mps > 0.0f &&
           IsValidWheelRadii(config.wheel_radius_m) &&
           mr::component::math::is_finite_scalar(
               config.wheel_acceleration_limit_mps2) &&
           config.wheel_acceleration_limit_mps2 >= 0.0f &&
           config.feedback_timeout_ms > 0U &&
           config.feedback_timeout_ms <= INT32_MAX &&
           config.wheel_velocity_pid.output_limit.enabled() &&
           mr::comp::cntlr::pid::IsConfigValid(config.wheel_velocity_pid) &&
           IsPositionHoldConfigValid(config.wheel_position_hold);
  }

  static bool IsPositionHoldConfigValid(
      const WheelPositionHoldConfig& config) {
    if (!config.enabled) {
      return true;
    }
    return mr::component::math::is_finite_scalar(config.enter_speed_mps) &&
           config.enter_speed_mps >= 0.0f &&
           mr::component::math::is_finite_scalar(config.enter_still_time_s) &&
           config.enter_still_time_s >= 0.0f &&
           mr::component::math::is_finite_scalar(
               config.max_position_step_rad) &&
           config.max_position_step_rad > 0.0f &&
           config.position_pid.output_limit.enabled() &&
           mr::comp::cntlr::pid::IsConfigValid(config.position_pid);
  }

  static bool IsZeroCommand(const mr::robotics::chassis::PlanarVelocity& command) {
    constexpr float kDeadband = 1.0e-4f;
    return std::fabs(command.vx_mps) <= kDeadband &&
           std::fabs(command.vy_mps) <= kDeadband &&
           std::fabs(command.wz_rad_s) <= kDeadband;
  }

  ChassisStatus PlanWheelSpeeds(float dt_s) {
    auto& wheel_speed_refs = output_.wheel_speed_ref_mps;
    if (!kinematics_.InverseKinematics(command_, wheel_speed_refs)) {
      return ChassisStatus::kKinematicsError;
    }
    if (!mr::robotics::chassis::ChassisKinematics::ScaleWheelSpeedsToLimit(
            wheel_speed_refs, config_.max_wheel_speed_mps)) {
      return ChassisStatus::kKinematicsError;
    }

    if (!wheel_speed_planner_.Apply(wheel_speed_refs, dt_s,
                                    wheel_speed_refs)) {
      return ChassisStatus::kInvalidArgument;
    }

    return ChassisStatus::kOk;
  }

  // 失联轮只准备零输出；重新收到测量时从已清空的 PID 状态起步。
  bool PrepareWheel(std::size_t index, float dt_s, bool hold, float& torque) {
    const auto& wheel = feedback_.wheels[index];
    auto& pid = wheel_velocity_pid_[index];
    if (!wheel.online) {
      torque = 0;
      pid.Reset();
    } else if (!hold) {
      const auto step = pid.Step(output_.wheel_speed_ref_mps[index], wheel.linear_velocity_mps, dt_s);
      if (!step.valid) return false;
      torque = step.output;
    }
    return motors_[index]->SetTorque(torque) == DEVICE_OK;
  }

  void IsolateWheel(std::size_t index) {
    motors_[index]->ClearPendingCommand();
    (void)motors_[index]->Relax();
    motor_enabled_[index] = false;
    feedback_.health.enabled_mask &= ~(1u << index);
    feedback_.health.fault_mask |= 1u << index;
    output_.wheel_output_torque_nm[index] = 0;
    wheel_velocity_pid_[index].Reset();
    wheel_position_hold_.Reset();
  }

  void EnterFault(uint32_t failed = 0) {
    (void)RelaxRegisteredMotors();
    // 逐轮样本和掩码必须来自同一周期，即使该轮采集最终触发了停机。
    feedback_.health.fault_mask |= failed;
    feedback_.health.enabled_mask = 0;
    ResetOutputState();
    state_ = ChassisState::kFault;
  }

  bool RelaxRegisteredMotors() {
    bool success = true;
    for (std::size_t index = 0; index < kWheelCount; ++index) {
      if (!motor_registered_[index]) continue;
      mr::motor::IMotor* motor = motors_[index];
      motor->ClearPendingCommand();
      const bool relaxed = motor->Relax() == 0;
      const bool committed = motor->CommitCommand() == 0;
      if (!relaxed || !committed) feedback_.health.fault_mask |= 1u << index;
      motor_enabled_[index] = false;
      success = success && relaxed && committed;
    }
    return success;
  }
  void ResetControlState() {
    feedback_ = {};
    for (std::size_t i = 0; i < kWheelCount; ++i)
      if (motor_registered_[i]) feedback_.health.registered_mask |= 1u << i;
    ResetOutputState();
  }
  void ResetOutputState() {
    command_ = {};
    has_valid_wheel_feedback_ = {};
    output_ = {};
    output_pending_ = false;
    feedback_updated_ = false;
    wheel_speed_planner_.Reset();
    wheel_position_hold_.Reset();
    for (auto& controller : wheel_velocity_pid_) {
      controller.Reset();
    }
  }

  // 底盘速度、轮径、PID 和反馈超时等参数。
  ChassisConfig config_{};
  // 车体与各车轮之间的正逆运动学计算器。
  mr::robotics::chassis::ChassisKinematics kinematics_{};
  // 按轮序绑定的电机设备。
  std::array<mr::motor::IMotor*, kWheelCount> motors_{};
  // 各轮独立注册与使能状态，允许单轮故障隔离。
  std::array<bool, kWheelCount> motor_registered_{};
  std::array<bool, kWheelCount> motor_enabled_{};
  // 各轮最近一次通过校验的反馈，用于诊断或短暂反馈丢失处理。
  std::array<ChassisWheelFeedback, kWheelCount> last_valid_wheel_feedback_{};
  // 标记各轮是否已有可用的历史反馈。
  std::array<bool, kWheelCount> has_valid_wheel_feedback_{};
  // 每个车轮独立的速度 PID 控制器。
  std::array<mr::comp::cntlr::pid, kWheelCount> wheel_velocity_pid_{};
  // 轮速目标加速度规划器。
  WheelSpeedPlanner<kWheelCount> wheel_speed_planner_{};
  // 零速度命令下可选的车轮位置保持策略。
  WheelPositionHold<kWheelCount> wheel_position_hold_{};
  // 最近一次接收的车体平面速度命令。
  mr::robotics::chassis::PlanarVelocity command_{};
  // 最近一次更新的底盘及车轮反馈。
  ChassisFeedback feedback_{};
  // 当前周期待提交给电机的输出。
  ChassisOutput output_{};
  // 底盘模块生命周期状态。
  ChassisState state_ = ChassisState::kUnregistered;
  // 已注册电机数量，用于限制初始化清理的遍历范围。
  std::size_t registered_motors_ = 0U;
  // 当前周期反馈是否已更新。
  bool feedback_updated_ = false;
  // 当前电机输出是否仍待提交。
  bool output_pending_ = false;
};

}  // namespace mr::module::chassis
