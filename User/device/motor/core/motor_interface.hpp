#pragma once

#include "device/motor/core/motor_state.hpp"
#include "device/device.h"

namespace mr::motor {

// Common direct motor interface for mechanisms with heterogeneous motor types.
// Commands and feedback use mechanism output-side units; an external transmission
// ratio is applied by the motor protocol implementation.
class IMotor {
 public:
  virtual ~IMotor() = default;
  virtual int8_t Register() = 0;
  virtual int8_t Enable() = 0;
  virtual int8_t Update() = 0;
  // 仅在项目明确允许的非控制/恢复阶段调用。可主动请求反馈的协议自行限频，绝不使能。
  virtual int8_t ProbeFeedback() { return DEVICE_ERR_UNSUPPORTED; }
  virtual int8_t Relax() = 0;
  virtual int8_t SetZero() = 0;
  virtual int8_t CommitCommand() = 0;
  virtual bool HasPendingCommand() const = 0;
  virtual void ClearPendingCommand() = 0;

  // MIT command: position [rad], velocity [rad/s], stiffness kp [N*m/rad],
  // damping kd [N*m/(rad/s)], and feed-forward torque [N*m], all on the
  // mechanism output side (joint side for a joint motor).
  virtual int8_t SetMIT(float position_rad, float velocity_rad_s,
                        float kp_nm_per_rad, float kd_nm_per_rad_s,
                        float torque_ff_nm) = 0;
  // Desired mechanism output torque [N*m]. Protocol converts this to the
  // motor-side command using the configured external transmission ratio.
  virtual int8_t SetTorque(float torque_nm) = 0;
  // Desired mechanism output speed [rad/s].
  virtual int8_t SetVelocity(float velocity_rad_s) = 0;
  // Desired mechanism output position [rad]; max_velocity_rad_s is an
  // output-side speed limit. Zero selects protocol default where supported.
  virtual int8_t SetPosition(float position_rad, float max_velocity_rad_s = 0.0f) = 0;
  // MotorState position, velocity, and torque feedback are output-side values.
  virtual MotorState GetState() const = 0;
};

}  // namespace mr::motor