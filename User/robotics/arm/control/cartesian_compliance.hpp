#pragma once

// Fixed-size Cartesian admittance and impedance primitives. Force and motion
// are expressed in the arm model world frame: [linear xyz; angular xyz].
#include "../core/types.hpp"
#include "../core/status.hpp"
#include "../kinematics/forward_kinematics.hpp"
#include "../kinematics/jacobian.hpp"
#include "../kinematics/pose_error.hpp"
#include "component/math/scalar.hpp"

namespace mr::robotics::arm::control {

using Wrench6 = mr::component::math::Matrix<6, 1>;

struct CartesianAdmittanceConfig {
  Twist6 virtual_mass;
  Twist6 damping;
  Twist6 stiffness;
  Twist6 max_velocity;
  Twist6 max_displacement;

  CartesianAdmittanceConfig()
      : virtual_mass(mr::component::math::matrix::ones<6, 1>()),
        damping(mr::component::math::matrix::zeros<6, 1>()),
        stiffness(mr::component::math::matrix::zeros<6, 1>()),
        max_velocity(mr::component::math::matrix::ones<6, 1>()),
        max_displacement(mr::component::math::matrix::ones<6, 1>()) {}
};

struct CartesianAdmittanceSample {
  Twist6 displacement;
  Twist6 velocity;
  Twist6 acceleration;
  Status status = Status::kNotConfigured;
};

class CartesianAdmittance {
 public:
  bool Configure(const CartesianAdmittanceConfig& config) {
    configured_ = false;
    if (!mr::component::math::matrix::is_finite(config.virtual_mass) ||
        !mr::component::math::matrix::is_finite(config.damping) ||
        !mr::component::math::matrix::is_finite(config.stiffness) ||
        !mr::component::math::matrix::is_finite(config.max_velocity) ||
        !mr::component::math::matrix::is_finite(config.max_displacement)) return false;
    for (int i = 0; i < 6; ++i) {
      if (config.virtual_mass[i][0] <= 0 || config.damping[i][0] < 0 ||
          config.stiffness[i][0] < 0 || config.max_velocity[i][0] <= 0 ||
          config.max_displacement[i][0] <= 0) return false;
    }
    config_ = config;
    configured_ = true;
    Reset();
    return true;
  }

  void Reset() {
    displacement_ = mr::component::math::matrix::zeros<6, 1>();
    velocity_ = mr::component::math::matrix::zeros<6, 1>();
  }

  CartesianAdmittanceSample Update(const Twist6& external_wrench, Scalar dt_s) {
    CartesianAdmittanceSample sample;
    sample.displacement = displacement_;
    sample.velocity = velocity_;
    if (!configured_) { sample.status = Status::kNotConfigured; return sample; }
    if (!mr::component::math::matrix::is_finite(external_wrench) ||
        !mr::component::math::is_positive_scalar(dt_s) || dt_s > 0.1f) {
      sample.status = Status::kInvalidInput;
      return sample;
    }
    for (int i = 0; i < 6; ++i) {
      const Scalar acceleration =
          (external_wrench[i][0] - config_.damping[i][0] * velocity_[i][0] -
           config_.stiffness[i][0] * displacement_[i][0]) / config_.virtual_mass[i][0];
      Scalar velocity = velocity_[i][0] + acceleration * dt_s;
      const Scalar max_velocity = config_.max_velocity[i][0];
      if (velocity > max_velocity) velocity = max_velocity;
      if (velocity < -max_velocity) velocity = -max_velocity;
      Scalar displacement = displacement_[i][0] + velocity * dt_s;
      const Scalar max_displacement = config_.max_displacement[i][0];
      if (displacement > max_displacement) {
        displacement = max_displacement;
        if (velocity > 0) velocity = 0;
      } else if (displacement < -max_displacement) {
        displacement = -max_displacement;
        if (velocity < 0) velocity = 0;
      }
      const Scalar previous_velocity = velocity_[i][0];
      velocity_[i][0] = velocity;
      displacement_[i][0] = displacement;
      sample.acceleration[i][0] = (velocity - previous_velocity) / dt_s;
    }
    sample.displacement = displacement_;
    sample.velocity = velocity_;
    sample.status = Status::kOk;
    return sample;
  }

 private:
  CartesianAdmittanceConfig config_{};
  Twist6 displacement_{};
  Twist6 velocity_{};
  bool configured_ = false;
};

struct CartesianImpedanceConfig {
  Twist6 stiffness;
  Twist6 damping;
  Wrench6 wrench_feedforward;
  CartesianImpedanceConfig()
      : stiffness(mr::component::math::matrix::zeros<6, 1>()),
        damping(mr::component::math::matrix::zeros<6, 1>()),
        wrench_feedforward(mr::component::math::matrix::zeros<6, 1>()) {}
};

template <int DoF>
struct CartesianImpedanceResult {
  Status status = Status::kInvalidInput;
  Wrench6 wrench{};
  JointVector<DoF> effort{};
  kinematics::PoseError pose_error{};
};

template <int DoF>
inline CartesianImpedanceResult<DoF> ComputeCartesianImpedance(
    const ArmModel<DoF>& model, const JointVector<DoF>& position,
    const Transform& target_pose, const Twist6& current_twist,
    const Twist6& desired_twist, const CartesianImpedanceConfig& config) {
  CartesianImpedanceResult<DoF> result;
  if (!IsModelValid(model)) { result.status = Status::kInvalidModel; return result; }
  if (!IsJointVectorFinite(position) || !IsTransformValid(target_pose) ||
      !mr::component::math::matrix::is_finite(current_twist) ||
      !mr::component::math::matrix::is_finite(desired_twist) ||
      !mr::component::math::matrix::is_finite(config.stiffness) ||
      !mr::component::math::matrix::is_finite(config.damping) ||
      !mr::component::math::matrix::is_finite(config.wrench_feedforward)) {
    result.status = Status::kInvalidInput;
    return result;
  }
  for (int i = 0; i < 6; ++i) {
    if (config.stiffness[i][0] < 0 || config.damping[i][0] < 0) {
      result.status = Status::kInvalidInput;
      return result;
    }
  }
  const Transform current_pose = kinematics::ForwardKinematics(model, position);
  result.pose_error = kinematics::ComputePoseError(target_pose, current_pose);
  kinematics::Jacobian<DoF> jacobian{};
  if (!result.pose_error.valid || !kinematics::TryComputeJacobian(model, position, &jacobian)) {
    result.status = Status::kNumericalFailure;
    return result;
  }
  const Twist6 velocity_error = desired_twist - current_twist;
  for (int i = 0; i < 6; ++i)
    result.wrench[i][0] = config.wrench_feedforward[i][0] +
                          config.stiffness[i][0] * result.pose_error.twist[i][0] +
                          config.damping[i][0] * velocity_error[i][0];
  result.effort = jacobian.transpose() * result.wrench;
  if (!mr::component::math::matrix::is_finite(result.effort) ||
      !mr::component::math::matrix::is_finite(result.wrench)) {
    result.effort = mr::component::math::matrix::zeros<DoF, 1>();
    result.wrench = mr::component::math::matrix::zeros<6, 1>();
    result.status = Status::kNumericalFailure;
    return result;
  }
  result.status = Status::kOk;
  return result;
}

}  // namespace mr::robotics::arm::control
