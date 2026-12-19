#include "app/gimbal_task.hpp"
#include "app/robot_config.hpp"
#include "board/bindings.hpp"
#include "bsp/adapters/can_port.hpp"
#include "bsp/time.h"
#include "device/motor/core/motor_aliases.hpp"
#include "task.h"

namespace app {
namespace {
using Motor = mr::motor::DmJ4310V1_2Motor;
GimbalCommand command{};
GimbalImuYaw base{};
GimbalTaskStatus latest{};

template <class T>
void Copy(T& to, const T& from) {
  taskENTER_CRITICAL();
  to = from;
  taskEXIT_CRITICAL();
}
Motor::Config MotorConfig(mr::motor::CanPort& port, const params::gimbal::Axis& axis) {
  return {&port, axis.master_id, axis.can_id, axis.reverse, params::kMotorFeedbackTimeoutMs};
}
}  // namespace

void SubmitGimbalCommand(const GimbalCommand& value) { Copy(command, value); }
void SubmitGimbalBaseYaw(const GimbalImuYaw& value) { Copy(base, value); }
GimbalTaskStatus ReadGimbalStatus() {
  GimbalTaskStatus out;
  Copy(out, latest);
  return out;
}

bool CreateGimbalTask() {
  using namespace params::gimbal;
  const auto id = BSP_CAN_FindEndpoint(board::bindings::kGimbalCan);
  if (id == BSP_CAN_ERR) return false;
  static mr::board::BspCanPort port{id, BSP_TIME_Get_ms};
  static Motor yaw{MotorConfig(port, kYaw), {kYaw.ratio}};
  static Motor pitch{MotorConfig(port, kPitch), {kPitch.ratio}};
  static mr::module::gimbal::YawPitchGimbal mechanism;
  static GimbalTask task;
  GimbalTaskConfig config;
  config.module.axes = {&yaw, &pitch};
  config.module.gains = {{{kYaw.kp, kYaw.kd}, {kPitch.kp, kPitch.kd}}};
  config.module.limits[0].cyclic = true;
  config.module.limits[1] = {kPitchMinRad, kPitchMaxRad, false};
  config.period_us = kPeriodUs;
  config.command_timeout_ms = kCommandTimeoutMs;
  config.imu_timeout_ms = kImuTimeoutMs;
  config.yaw_zero_offset_rad = kYawZeroRad;
  config.pitch_rate_rad_s = kPitchRateRadS;
  config.allow_idle_probe = kAllowProbe;
  GimbalTaskIo io;
  io.now_ms = [](void*) { return BSP_TIME_Get_ms(); };
  io.read_command = [](void*, GimbalCommand* out) { Copy(*out, command); return out->valid; };
  // 使用底座航向。头部 IMU 不可直接代入这个变换。
  io.read_imu_yaw = [](void*, GimbalImuYaw* out) { Copy(*out, base); return out->valid; };
  io.publish_status = [](void*, const GimbalTaskStatus* state) { Copy(latest, *state); return true; };
  return task.Start(mechanism, io, config);
}
}  // namespace app
