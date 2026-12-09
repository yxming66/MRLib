#pragma once

#include "module/attitude/attitude.hpp"

namespace app::imu {

enum class CalibrationStatus : uint8_t { kIdle, kCollecting, kComplete, kTimedOut };

struct ImuReading {
  // 传感器坐标：加速度 m/s²，角速度 rad/s（已减去当前生效的偏置）。
  MrImuSample sample{};
  MrVector3 raw_gyro_rad_s{};
  MrVector3 gyro_bias_rad_s{};
  // 与 sample 同帧；使用姿态前检查 attitude.valid。
  mr::module::attitude::Feedback attitude{};
  float temperature_c = 0.0f;
  bool temperature_valid = false;
  uint32_t failed_frames = 0;
  uint32_t calibration_samples = 0;
  int8_t init_result = -1;
  bool estimator_configured = false;
  CalibrationStatus calibration_status = CalibrationStatus::kIdle;
};

// 在调度器就绪后创建静态采集任务。
bool CreateTask();
// 仅在任务上下文调用。返回 sample.valid；姿态有效性单独看 attitude.valid。
bool ReadLatestImu(ImuReading& reading);

}  // namespace app::imu
