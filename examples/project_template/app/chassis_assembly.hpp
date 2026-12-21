#pragma once
#include <array>
#include "app/robot_config.hpp"
#include "device/motor/motor.hpp"
#include "module/chassis/chassis.hpp"

namespace app {
inline mr::motor::MotorInstanceConfig<mr::motor::MotorKind::RM> WheelMotorConfig(
    mr::motor::CanPort& port, mr::motor::RmCommandBus& commands, std::size_t index) {
  mr::motor::MotorInstanceConfig<mr::motor::MotorKind::RM> config;
  config.port = &port;
  config.commands = &commands;
  config.id = params::chassis::kWheelFeedbackIds[index];
  config.reverse = params::chassis::kWheelReverse[index];
  config.feedback_timeout_ms = params::kMotorFeedbackTimeoutMs;
  return config;
}

// 电机对象由工程持有；chassis 直接绑定电机并拥有轮半径和运动学配置。
class ChassisAssembly final {
 public:
  explicit ChassisAssembly(mr::motor::CanPort& port)
      : commands(port),
        front_right(WheelMotorConfig(port, commands, 0), {params::chassis::kExternalRatio}),
        front_left(WheelMotorConfig(port, commands, 1), {params::chassis::kExternalRatio}),
        rear_left(WheelMotorConfig(port, commands, 2), {params::chassis::kExternalRatio}),
        rear_right(WheelMotorConfig(port, commands, 3), {params::chassis::kExternalRatio}) {}
  ChassisAssembly(const ChassisAssembly&) = delete;
  ChassisAssembly& operator=(const ChassisAssembly&) = delete;

  int8_t RegisterFeedback() {
    for (auto* motor : Motors()) {
      const auto result = motor->Register();
      if (result != DEVICE_OK) return result;
    }
    return DEVICE_OK;
  }
  uint8_t PollFeedback() {
    uint8_t online_mask = 0;
    const auto motors = Motors();
    for (std::size_t i = 0; i < motors.size(); ++i) {
      feedback_results[i] = motors[i]->Update();
      const auto state = motors[i]->GetState();
      feedback[i].position_rad = state.position_rad;
      feedback[i].velocity_rad_s = state.velocity_rad_s;
      feedback[i].torque_nm = state.torque_nm;
      feedback[i].temperature_c = state.temperature_c;
      feedback[i].timestamp_ms = state.last_feedback_tick;
      feedback[i].sequence = state.feedback_sequence;
      feedback[i].online = feedback_results[i] == DEVICE_OK && state.online &&
                           state.feedback_valid && state.position_valid &&
                           !state.protocol_fault && !state.temperature_limit_latched;
      if (feedback[i].online) online_mask |= static_cast<uint8_t>(1u << i);
    }
    return online_mask;
  }
  std::array<mr::motor::RmM3508Motor*, 4> Motors() {
    return {&front_right, &front_left, &rear_left, &rear_right};
  }

  mr::motor::RmCommandBus commands;
  mr::motor::RmM3508Motor front_right, front_left, rear_left, rear_right;
  mr::module::chassis::Chassis chassis;
  struct MotorFeedback {
    uint32_t timestamp_ms = 0;
    uint32_t sequence = 0;
    float position_rad = 0.0f;
    float velocity_rad_s = 0.0f;
    float torque_nm = 0.0f;
    float temperature_c = 0.0f;
    bool online = false;
  };
  std::array<MotorFeedback, 4> feedback{};
  std::array<int8_t, 4> feedback_results{};
};
}  // namespace app
