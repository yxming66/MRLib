#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "component/math/scalar.hpp"
#include "module/actuator_health.hpp"
#include "device/motor/core/motor_interface.hpp"

namespace mr::module::gimbal {

enum class Lifecycle : uint8_t { kUninitialized, kReady, kEnabled, kFault };
enum class Status : uint8_t {
  kOk = 0, kInvalidArgument, kInvalidState, kInvalidConfiguration,
  kDeviceError, kInvalidFeedback,
};

struct AxisGains { float kp = 0.0f; float kd = 0.0f; };
struct AxisLimits {
  float min_rad = -component::math::kPi;
  float max_rad = component::math::kPi;
  // Cyclic axes have no mechanical position limit. Their output target is
  // resolved as feedback + wrap_to_pi(requested - feedback), i.e. the shortest
  // rotation from the current angle, so crossing +/-pi is continuous.
  bool cyclic = false;
};

template <std::size_t AxisCount>
struct AxisConfig {
  std::array<motor::IMotor*, AxisCount> axes{};
  std::array<AxisGains, AxisCount> gains{};
  std::array<AxisLimits, AxisCount> limits{};
  // If enabled, an axis registration, feedback, enable, or output failure
  // isolates that axis while the remaining axes continue operating.
  bool continue_on_axis_failure = false;
  // 可选板级力矩控制：输入轴号、限位或环形处理后的角差和反馈，返回 N·m。
  float (*torque_control)(const void*, std::size_t, float, const motor::MotorState&) = nullptr;
  const void* control_context = nullptr;
  uint32_t torque_control_mask = UINT32_MAX;
};

// 轴组最近一次下发/记录的运动命令。加速度用于保留轨迹信息；当前 MIT 电机接口只消费位置和速度。
template <std::size_t AxisCount>
struct AxisCommand {
  std::array<float, AxisCount> position_rad{};
  std::array<float, AxisCount> velocity_rad_s{};
  std::array<float, AxisCount> acceleration_rad_s2{};
};

template <std::size_t AxisCount>
struct AxisFeedback {
  std::array<float, AxisCount> angles{};
  std::array<motor::MotorState, AxisCount> axes{};
  bool valid = false;  // 所有轴的测量均有效；部分运行时查 health.valid_mask。
  ActuatorHealth health{};
};

}  // namespace mr::module::gimbal
