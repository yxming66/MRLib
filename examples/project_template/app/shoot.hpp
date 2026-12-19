#pragma once

#include "module/shoot/shoot.hpp"

namespace app::shoot {

struct DebugVariables {
  mr::module::shoot::Status status = mr::module::shoot::Status::kInvalidState;
  mr::module::ActuatorHealth health{};
  bool flush_attempted = false;
  int8_t flush_result = DEVICE_ERR;
  uint32_t heartbeat = 0;
  bool fault = false;
  bool stop_attempted = false;
  int8_t stop_flush_result = DEVICE_ERR;  // 故障后的零帧发送结果，保留原周期的 flush_result。
  mr::module::shoot::Mode mode = mr::module::shoot::Mode::kSafe;
  bool ready = false;
  bool fire = false;
  std::array<float, 2> friction_target_rpm{};
  std::array<float, 2> friction_feedback_rpm{};
  float trigger_target_position_rad = 0.0f;
  float trigger_feedback_position_rad = 0.0f;
};

extern DebugVariables g_shoot_debug;

bool SubmitCommand(const mr::module::shoot::Command& command);
bool SubmitHeatData(const mr::module::shoot::HeatData& data);
DebugVariables ReadSnapshot();
bool CreateShootTask();

}  // namespace app::shoot
