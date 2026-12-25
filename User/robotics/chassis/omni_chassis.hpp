#pragma once

// 四全向轮（X 型/叉型布置）运动学模型。
// 轮序与麦克纳姆模型一致：右前、左前、左后、右后。
// vx/vy 为车体系平移速度（m/s），wz 为绕车体 Z 轴角速度（rad/s），
// 输出为各轮轮缘线速度（m/s）。
// 四全向轮叉型布置的混控矩阵与麦克纳姆轮相同；几何参数使用
// wheelbase/trackwidth 为车体中心到轮接地中心的半距，旋转半径为两者之和。

#include <array>

#include "component/math/scalar.hpp"
#include "robotics/chassis/mecanum_chassis.hpp"
#include "robotics/chassis/types.hpp"

namespace mr::robotics::chassis {

struct OmniGeometry {
  float wheelbase_m = 0.0f;
  float trackwidth_m = 0.0f;

  float RotationRadius() const { return wheelbase_m + trackwidth_m; }
  bool IsValid() const {
    return mr::component::math::is_finite_scalar(wheelbase_m) &&
           mr::component::math::is_finite_scalar(trackwidth_m) &&
           wheelbase_m >= 0.0f && trackwidth_m >= 0.0f &&
           RotationRadius() > 1e-5f;
  }
};

enum class OmniWheel : unsigned {
  kFrontRight = 0,
  kFrontLeft = 1,
  kRearLeft = 2,
  kRearRight = 3,
};

class OmniChassis {
 public:
  static constexpr unsigned kWheelCount = 4U;
  using WheelSpeeds = std::array<float, kWheelCount>;

  constexpr OmniChassis() = default;
  explicit constexpr OmniChassis(const OmniGeometry& geometry)
      : geometry_(geometry) {}

  void SetGeometry(const OmniGeometry& geometry) { geometry_ = geometry; }
  const OmniGeometry& geometry() const { return geometry_; }
  bool IsValid() const { return geometry_.IsValid(); }

  bool InverseKinematics(const PlanarVelocity& body_velocity,
                         WheelSpeeds& wheel_speeds) const {
    if (!IsValid() || !IsFinite(body_velocity)) {
      wheel_speeds = {};
      return false;
    }
    const float wz_term = geometry_.RotationRadius() * body_velocity.wz_rad_s;
    wheel_speeds[Index(OmniWheel::kFrontRight)] =
        -body_velocity.vx_mps - body_velocity.vy_mps - wz_term;
    wheel_speeds[Index(OmniWheel::kFrontLeft)] =
        body_velocity.vx_mps - body_velocity.vy_mps - wz_term;
    wheel_speeds[Index(OmniWheel::kRearLeft)] =
        body_velocity.vx_mps + body_velocity.vy_mps - wz_term;
    wheel_speeds[Index(OmniWheel::kRearRight)] =
        -body_velocity.vx_mps + body_velocity.vy_mps - wz_term;
    return true;
  }

  bool ForwardKinematics(const WheelSpeeds& wheel_speeds,
                         PlanarVelocity& body_velocity) const {
    if (!IsValid() || !IsFinite(wheel_speeds)) {
      body_velocity = {};
      return false;
    }
    const float v0 = wheel_speeds[Index(OmniWheel::kFrontRight)];
    const float v1 = wheel_speeds[Index(OmniWheel::kFrontLeft)];
    const float v2 = wheel_speeds[Index(OmniWheel::kRearLeft)];
    const float v3 = wheel_speeds[Index(OmniWheel::kRearRight)];
    const float k = geometry_.RotationRadius();
    body_velocity.vx_mps = 0.25f * (-v0 + v1 + v2 - v3);
    body_velocity.vy_mps = 0.25f * (-v0 - v1 + v2 + v3);
    body_velocity.wz_rad_s = -0.25f * (v0 + v1 + v2 + v3) / k;
    return true;
  }

  static float MaxAbsWheelSpeed(const WheelSpeeds& wheel_speeds) {
    return mr::robotics::chassis::MaxAbsWheelSpeed(wheel_speeds);
  }
  static bool ScaleWheelSpeedsToLimit(WheelSpeeds& wheel_speeds,
                                      float max_abs_speed_mps) {
    return mr::robotics::chassis::ScaleWheelSpeedsToLimit(
        wheel_speeds, max_abs_speed_mps);
  }

 private:
  static constexpr unsigned Index(OmniWheel wheel) {
    return static_cast<unsigned>(wheel);
  }
  static bool IsFinite(const PlanarVelocity& velocity) {
    return mr::robotics::chassis::IsFinite(velocity);
  }
  static bool IsFinite(const WheelSpeeds& wheel_speeds) {
    return mr::robotics::chassis::IsFinite(wheel_speeds);
  }
  OmniGeometry geometry_{};
};

}  // namespace mr::robotics::chassis
