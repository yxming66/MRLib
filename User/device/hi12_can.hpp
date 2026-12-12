#pragma once

#include <cstdint>
#include "device/imu/imu_sample.h"

namespace mr::device::hi12 {

// HI12 J1939 classic-CAN receiver. The BSP callback/queue feeds each received
// frame to Observe(); the application polls TakeSample() from its IMU task.
class CanReceiver {
 public:
  enum class Result : uint8_t { kIgnored, kAccepted, kInvalid };
  explicit CanReceiver(uint8_t node_address = 8, uint32_t timeout_us = 30000)
      : node_address_(node_address), timeout_us_(timeout_us) {}

  // id is the raw 29-bit extended identifier, len is bytes (not DLC encoding).
  Result Observe(uint32_t id, bool extended, bool remote, const uint8_t* data,
                 uint8_t len, uint64_t timestamp_us) {
    if (!extended || remote || data == nullptr) return Result::kIgnored;
    if (len != 8 || node_address_ == 0 || node_address_ > 126) return Result::kInvalid;
    const uint32_t pgn = (id >> 8) & 0x3FFFFU;
    const uint8_t source = static_cast<uint8_t>(id);
    if (source != node_address_) return Result::kIgnored;
    if (pgn == 0x0FF34U) {
      for (unsigned i = 0; i < 3; ++i) {
        const int16_t raw = ReadI16(data + i * 2);
        acceleration_[i] = static_cast<float>(raw) * 0.00048828f * 9.8f;
      }
      have_acceleration_ = true;
      acceleration_time_us_ = timestamp_us;
      acceleration_dirty_ = true;
      return Result::kAccepted;
    }
    if (pgn == 0x0FF37U) {
      constexpr float kDegToRad = 0.017453292519943295f;
      for (unsigned i = 0; i < 3; ++i) {
        const int16_t raw = ReadI16(data + i * 2);
        gyro_[i] = static_cast<float>(raw) * 0.061035f * kDegToRad;
      }
      have_gyro_ = true;
      gyro_time_us_ = timestamp_us;
      gyro_dirty_ = true;
      return Result::kAccepted;
    }
    return Result::kIgnored;
  }

  // Produces one raw-IMU sample after both ACC and GYR have updated since the
  // previous sample. The host attitude Estimator still performs fusion.
  bool TakeSample(uint64_t now_us, MrImuSample* out) {
    if (out == nullptr || !have_acceleration_ || !have_gyro_ ||
        !acceleration_dirty_ || !gyro_dirty_) return false;
    const uint64_t timestamp = acceleration_time_us_ < gyro_time_us_
                                   ? acceleration_time_us_ : gyro_time_us_;
    if (now_us < timestamp || now_us - timestamp > timeout_us_) return false;
    out->acceleration_mps2 = {acceleration_[0], acceleration_[1], acceleration_[2]};
    out->angular_velocity_rad_s = {gyro_[0], gyro_[1], gyro_[2]};
    out->timestamp_us = timestamp;
    out->sequence = ++sequence_;
    out->valid = true;
    out->source = MrImuSource_kHi12;
    acceleration_dirty_ = gyro_dirty_ = false;
    return true;
  }

 private:
  static int16_t ReadI16(const uint8_t* p) {
    const uint16_t u = static_cast<uint16_t>(p[0]) |
                       (static_cast<uint16_t>(p[1]) << 8);
    return static_cast<int16_t>(u);
  }
  uint8_t node_address_;
  uint32_t timeout_us_;
  float acceleration_[3]{};
  float gyro_[3]{};
  uint64_t acceleration_time_us_ = 0, gyro_time_us_ = 0;
  uint32_t sequence_ = 0;
  bool have_acceleration_ = false, have_gyro_ = false;
  bool acceleration_dirty_ = false, gyro_dirty_ = false;
};

}  // namespace mr::device::hi12


