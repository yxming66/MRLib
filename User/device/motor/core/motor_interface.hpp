#pragma once

#include "device/motor/core/motor_state.hpp"

namespace mr::motor {

// Common direct motor interface for mechanisms with heterogeneous motor types.
class IMotor {
 public:
  virtual ~IMotor() = default;
  virtual int8_t Register() = 0;
  virtual int8_t Enable() = 0;
  virtual int8_t Update() = 0;
  virtual int8_t Relax() = 0;
  virtual int8_t SetZero() = 0;
  virtual int8_t CommitCommand() = 0;
  virtual bool HasPendingCommand() const = 0;
  virtual void ClearPendingCommand() = 0;
  virtual int8_t SetMIT(float position, float velocity, float kp, float kd,
                        float torque_ff) = 0;
  virtual int8_t SetTorque(float torque_nm) = 0;
  virtual int8_t SetVelocity(float velocity_rad_s) = 0;
  virtual int8_t SetPosition(float position_rad, float max_velocity_rad_s = 0.0f) = 0;
  virtual MotorState GetState() const = 0;
};

}  // namespace mr::motor
