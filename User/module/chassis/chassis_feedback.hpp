#pragma once

#include <cstdint>

namespace mr::module::chassis {

struct ChassisWheelFeedback {
  float position_rad = 0.0f;
  float velocity_rad_s = 0.0f;
  float linear_velocity_mps = 0.0f;
  float output_torque_nm = 0.0f;
  float temperature_c = 0.0f;
  int8_t update_result = 0;
  bool online = false;
  uint32_t timestamp_ms = 0U;
  uint32_t sequence = 0U;
};

}  // namespace mr::module::chassis