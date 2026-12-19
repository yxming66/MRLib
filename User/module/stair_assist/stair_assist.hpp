#pragma once

#include <array>
#include <cstddef>
#include <cmath>
#include <cstdint>
#include "module/actuator_health.hpp"

namespace mr::module::stair_assist {

enum class Status : uint8_t {
  kOk,
  kInvalidArgument,
  kInvalidConfiguration,
  kInvalidState,
  kStaleFeedback,
  kDeviceError,
};

enum class State : uint8_t { kUnregistered, kRegistered, kEnabled, kFault };

struct AxisFeedback {
  float position = 0.0f;
  float velocity = 0.0f;
  uint32_t timestamp_ms = 0;
  bool online = false;
};

// Project adapters convert physical units to each motor's native output units.
// CommitCommand may transmit immediately (DM) or stage a shared bus (RM).
class AxisDevice {
 public:
  virtual ~AxisDevice() = default;
  virtual int8_t Register() = 0;
  virtual int8_t Enable() = 0;
  virtual int8_t UpdateFeedback(AxisFeedback& feedback) = 0;
  virtual int8_t SetPosition(float position, float max_velocity) = 0;
  virtual int8_t SetVelocity(float velocity) = 0;
  virtual int8_t UpdateCommand() = 0;
  virtual int8_t CommitCommand() = 0;
  virtual void ClearPendingCommand() = 0;
  virtual int8_t Relax() = 0;
};

struct Config {
  float min_front_angle_rad = 0.0f;
  float max_front_angle_rad = 0.0f;
  float max_front_speed_rad_s = 0.0f;
  float min_support_extension_mm = 0.0f;
  float max_support_extension_mm = 0.0f;
  float max_support_speed_mm_s = 0.0f;
  float max_track_speed_rad_s = 0.0f;
  uint32_t feedback_timeout_ms = 0;
};

struct Command {
  float front_angle_rad = 0.0f;
  float support_extension_mm = 0.0f;
  float left_track_speed_rad_s = 0.0f;
  float right_track_speed_rad_s = 0.0f;
};

struct Devices {
  AxisDevice* front_pivot = nullptr;
  AxisDevice* rear_support = nullptr;
  AxisDevice* left_track = nullptr;
  AxisDevice* right_track = nullptr;
};

struct Feedback {
  AxisFeedback front_pivot{};
  AxisFeedback rear_support{};
  AxisFeedback left_track{};
  AxisFeedback right_track{};
  bool valid = false;
  ActuatorHealth health{};  // 前摆、后撑、左履带、右履带。
};

// Coordinates the four actuators only. Climb sequencing and input selection
// stay in the application. All device storage remains owned by the caller.
class StairAssist final {
 public:
  Status Register(const Config& config, const Devices& devices) {
    if (state_ != State::kUnregistered) return Status::kInvalidState;
    if (!ValidConfig(config)) return Status::kInvalidConfiguration;
    if (!devices.front_pivot || !devices.rear_support || !devices.left_track ||
        !devices.right_track)
      return Status::kInvalidArgument;

    config_ = config;
    devices_ = devices;
    const auto axes = Axes();
    for (std::size_t i = 0; i < axes.size(); ++i)
      for (std::size_t j = 0; j < i; ++j)
        if (axes[i] == axes[j]) return Status::kInvalidArgument;
    for (std::size_t i = 0; i < axes.size(); ++i) {
      if (axes[i]->Register() != 0) {
        feedback_.health.fault_mask |= 1u << i;
        state_ = State::kFault;
        return Status::kDeviceError;
      }
      feedback_.health.registered_mask |= 1u << i;
    }
    state_ = State::kRegistered;
    return Status::kOk;
  }

  // 执行器适配器负责协议握手；需要回执的轴只能在确认后报告可用。
  Status Enable() {
    if (state_ != State::kRegistered) return Status::kInvalidState;
    const auto axes = Axes();
    feedback_.health.fault_mask = 0;
    for (std::size_t i = 0; i < axes.size(); ++i) {
      if (axes[i]->Enable() != 0) return DeviceFault(i);
      feedback_.health.enabled_mask |= 1u << i;
    }
    state_ = State::kEnabled;
    return Status::kOk;
  }

  Status Disable() {
    if (state_ == State::kUnregistered) return Status::kInvalidState;
    const bool ok = ReleaseAxes() && feedback_.health.registered_mask == kAll;
    state_ = ok ? State::kRegistered : State::kFault;
    return ok ? Status::kOk : Status::kDeviceError;
  }

  Status UpdateFeedback(uint32_t now_ms) {
    if (state_ != State::kEnabled || output_pending_) return Status::kInvalidState;
    auto& health = feedback_.health;
    health.valid_mask = health.online_mask = health.fault_mask = health.submitted_mask = 0;
    const auto axes = Axes();
    AxisFeedback* values[] = {&feedback_.front_pivot, &feedback_.rear_support,
                              &feedback_.left_track, &feedback_.right_track};
    for (std::size_t i = 0; i < axes.size(); ++i) {
      auto& sample = *values[i];
      sample = {};
      const auto result = axes[i]->UpdateFeedback(sample);
      if (sample.online) health.online_mask |= 1u << i;
      if (result == 0 && sample.online && now_ms - sample.timestamp_ms <= config_.feedback_timeout_ms &&
          std::isfinite(sample.position) && std::isfinite(sample.velocity)) health.valid_mask |= 1u << i;
      else health.fault_mask |= 1u << i;
    }
    feedback_.valid = health.valid_mask == kAll;
    if (!feedback_.valid) command_valid_ = false;
    return feedback_.valid ? Status::kOk : Status::kStaleFeedback;
  }

  Status SetCommand(const Command& command) {
    if (state_ != State::kEnabled || output_pending_) return Status::kInvalidState;
    command_valid_ = false;
    if (!std::isfinite(command.front_angle_rad) ||
        !std::isfinite(command.support_extension_mm) ||
        !std::isfinite(command.left_track_speed_rad_s) ||
        !std::isfinite(command.right_track_speed_rad_s))
      return Status::kInvalidArgument;
    if (command.front_angle_rad < config_.min_front_angle_rad ||
        command.front_angle_rad > config_.max_front_angle_rad ||
        command.support_extension_mm < config_.min_support_extension_mm ||
        command.support_extension_mm > config_.max_support_extension_mm ||
        std::fabs(command.left_track_speed_rad_s) > config_.max_track_speed_rad_s ||
        std::fabs(command.right_track_speed_rad_s) > config_.max_track_speed_rad_s)
      return Status::kInvalidArgument;
    command_ = command;
    command_valid_ = true;
    return Status::kOk;
  }

  // 正常路径只准备命令；设备失败时撤销待发命令并 Relax，后者可能发送失能帧。
  Status PrepareOutput() {
    if (state_ != State::kEnabled || !feedback_.valid || !command_valid_ || output_pending_)
      return Status::kInvalidState;
    const auto axes = Axes();
    if (axes[0]->SetPosition(command_.front_angle_rad, config_.max_front_speed_rad_s) != 0)
      return DeviceFault(0);
    if (axes[1]->SetPosition(command_.support_extension_mm, config_.max_support_speed_mm_s) != 0)
      return DeviceFault(1);
    if (axes[2]->SetVelocity(command_.left_track_speed_rad_s) != 0) return DeviceFault(2);
    if (axes[3]->SetVelocity(command_.right_track_speed_rad_s) != 0) return DeviceFault(3);
    for (std::size_t i = 0; i < axes.size(); ++i)
      if (axes[i]->UpdateCommand() != 0) return DeviceFault(i);
    output_pending_ = true;
    feedback_.valid = false;
    return Status::kOk;
  }

  // DM commits transmit immediately; RM adapters may only stage to a shared bus.
  Status CommitOutput() {
    if (state_ != State::kEnabled || !output_pending_) return Status::kInvalidState;
    const auto axes = Axes();
    for (std::size_t i = 0; i < axes.size(); ++i) {
      if (axes[i]->CommitCommand() != 0) return DeviceFault(i);
      feedback_.health.submitted_mask |= 1u << i;
    }
    output_pending_ = false;
    return Status::kOk;
  }

  State state() const { return state_; }
  const Command& command() const { return command_; }
  const Feedback& feedback() const { return feedback_; }
  bool output_pending() const { return output_pending_; }

 private:
  static constexpr uint32_t kAll = 0x0fu;
  Status DeviceFault(std::size_t i) {
    feedback_.health.fault_mask |= 1u << i;
    (void)ReleaseAxes();
    state_ = State::kFault;
    return Status::kDeviceError;
  }
  bool ReleaseAxes() {
    bool ok = true;
    const auto axes = Axes();
    for (std::size_t i = 0; i < axes.size(); ++i) {
      if (!(feedback_.health.registered_mask & (1u << i))) continue;
      axes[i]->ClearPendingCommand();
      if (axes[i]->Relax() != 0) {
        feedback_.health.fault_mask |= 1u << i;
        ok = false;
      }
    }
    command_ = {};
    output_pending_ = command_valid_ = feedback_.valid = false;
    feedback_.health.enabled_mask = 0;
    return ok;
  }

  static bool ValidConfig(const Config& c) {
    return std::isfinite(c.min_front_angle_rad) && std::isfinite(c.max_front_angle_rad) &&
           c.min_front_angle_rad < c.max_front_angle_rad &&
           std::isfinite(c.max_front_speed_rad_s) && c.max_front_speed_rad_s > 0.0f &&
           std::isfinite(c.min_support_extension_mm) &&
           std::isfinite(c.max_support_extension_mm) &&
           c.min_support_extension_mm < c.max_support_extension_mm &&
           std::isfinite(c.max_support_speed_mm_s) && c.max_support_speed_mm_s > 0.0f &&
           std::isfinite(c.max_track_speed_rad_s) && c.max_track_speed_rad_s > 0.0f &&
           c.feedback_timeout_ms > 0 && c.feedback_timeout_ms <= INT32_MAX;
  }

  std::array<AxisDevice*, 4> Axes() const {
    return {devices_.front_pivot, devices_.rear_support,
            devices_.left_track, devices_.right_track};
  }

  // 楼梯辅助机构的角度、行程、速度和反馈超时配置。
  Config config_{};
  // 前摆轴、后支撑轴和左右履带设备绑定。
  Devices devices_{};
  // 最近一次接收的机构运动目标。
  Command command_{};
  // 最近一次采集的四组机构反馈。
  Feedback feedback_{};
  // 模块注册、运行或故障状态。
  State state_ = State::kUnregistered;
  // 是否存在尚未提交的电机输出命令。
  bool output_pending_ = false;
  bool command_valid_ = false;  // 首次使能、丢反馈或非法命令后须重新交付有效目标。
};

}  // namespace mr::module::stair_assist
