#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

#include "forward_kinematics.hpp"
#include "pose_error.hpp"

namespace mr::robotics::arm::kinematics::spherical_wrist {

namespace internal {
using mr::component::math::kPi;
using mr::component::math::kTwoPi;
using mr::component::math::matrix::dot;
using mr::component::math::vector3f::cross;
using mr::robotics::core::RotationFromAxisAngle;
using mr::robotics::core::RotationOf;
using mr::robotics::core::TranslationOf;

constexpr Scalar kAxisTolerance = 1.0e-5f;
constexpr Scalar kLengthToleranceM = 1.0e-5f;

inline Vec3 Perpendicular(const Vec3& v, const Vec3& axis) {
  return v - axis * dot(v, axis);
}

inline Scalar AngleAbout(const Vec3& axis, const Vec3& from, const Vec3& to) {
  const Vec3 start = Perpendicular(from, axis);
  const Vec3 end = Perpendicular(to, axis);
  return std::atan2(dot(axis, cross(start, end)), dot(start, end));
}

// Solve A*cos(q) + B*sin(q) = C, including the free-angle case.
struct Angles {
  std::array<Scalar, 2> values{};
  int count = 0;
  const Scalar* begin() const { return values.data(); }
  const Scalar* end() const { return values.data() + count; }
};

inline Angles SolveTrig(Scalar a, Scalar b, Scalar c, Scalar reference) {
  const Scalar radius = std::sqrt(a * a + b * b);
  if (radius <= 1.0e-8f) return {{reference, 0.0f}, std::abs(c) <= 1.0e-7f ? 1 : 0};
  const Scalar ratio = c / radius;
  if (std::abs(ratio) > 1.0f + 2.0e-6f) return {};
  const Scalar phase = std::atan2(b, a);
  const Scalar offset = std::acos(std::clamp(ratio, -1.0f, 1.0f));
  if (offset == 0.0f || offset == kPi) return {{phase + offset, 0.0f}, 1};
  return {{phase + offset, phase - offset}, 2};
}

// Find the equivalent angle closest to the previous command, within limits.
inline bool FitAngle(Scalar angle, Scalar reference, const JointLimits& limits,
                     bool enforce_limits, Scalar& fitted) {
  if (!std::isfinite(angle)) return false;
  Scalar turns = std::round((reference - angle) / kTwoPi);
  if (!enforce_limits || !limits.position_enabled) {
    fitted = angle + turns * kTwoPi;
    return true;
  }
  constexpr Scalar kRoundoff = 2.0e-6f;
  const Scalar min_turn = std::ceil((limits.position_min - angle - kRoundoff) / kTwoPi);
  const Scalar max_turn = std::floor((limits.position_max - angle + kRoundoff) / kTwoPi);
  if (min_turn > max_turn) return false;
  fitted = std::clamp(angle + std::clamp(turns, min_turn, max_turn) * kTwoPi,
                      limits.position_min, limits.position_max);
  return true;
}

struct Geometry {
  KinematicFrames<6> home;
  Vec3 wrist_center;
  Vec3 wrist_to_tool;
  Scalar elbow_sign = 1.0f;//j1,j2轴是否同向
  
/*校验球形腕机械臂模型*/
  bool Configure(const ArmModel<6>& model) {
    for (int i = 0; i < 6; ++i) {
      if (model.Joint(i).type != JointType::kRevolute) return false;
    }
    if (!ComputeKinematicFrames(model, JointVector<6>{}, &home)) return false;
    const auto& a = home.joint_axis_world;
    const auto& o = home.joint_origin_world;
    if (std::abs(dot(a[0], a[1])) > kAxisTolerance ||
        cross(a[1], a[2]).norm() > kAxisTolerance) return false;
    elbow_sign = dot(a[1], a[2]) < 0.0f ? -1.0f : 1.0f;
    /*校验wrist_center

    求point_axis4&axis5，但由于可能异面，所以求axis交点位置
    axis4上的点 P = o₃ + t·a₃ 
    axis5上的点 Q = o₄ + s·a₄ ;交点为伪wrist_center,由P=Q,δ = o₄ − o₃
      =>t·â₃ − s·â₄ = δ
      令vec_o₄toP(t) = P(t) − o₄ = t·â₃ − δ
    求vec_o₄toP垂直分量模长：
      dist⊥²(t) = ‖vec_o₄toP(t)‖² − (vec_o₄toP(t)·â₄)²  ≡  f(t)；
        其中  ‖vec_o₄toP(t)‖² = t² − 2t(â₃·δ) + ‖δ‖²
              vec_o₄toP(t)·â₄ = t·d − δ·â₄
    求f(t)min:
      d = â₃ · â₄
      f(t) = t²(1 − d²) − 2t[(â₃·δ) − d(δ·â₄)] + [‖δ‖² − (δ·â₄)²]
      df/dt = 2t(1 − d²) − 2[(â₃·δ) − d(δ·â₄)] = 0
      t* = [(â₃·δ) − d(δ·â₄)] / (1 − d²)
    得伪腕心p_wc = o₃ + t*·â₃
    校验腕心是否落在axis5&axis6：
      ‖(p_wc − o₄) − [(p_wc − o₄)·â₄]â₄‖ ≤ ε
      ‖(p_wc − o₅) − [(p_wc − o₅)·â₅]â₅‖ ≤ ε

    酣畅淋漓！！！
    */
    const Scalar axes_dot = dot(a[3], a[4]);
    const Scalar determinant = 1.0f - axes_dot * axes_dot;
    if (determinant <= kAxisTolerance || cross(a[4], a[5]).norm() <= kAxisTolerance)
      return false;
    const Vec3 delta = o[4] - o[3];
    const Scalar along_j4 = (dot(a[3], delta) - axes_dot * dot(a[4], delta)) / determinant;
    wrist_center = o[3] + a[3] * along_j4;

    if (Perpendicular(wrist_center - o[4], a[4]).norm() > kLengthToleranceM ||
        Perpendicular(wrist_center - o[5], a[5]).norm() > kLengthToleranceM) return false;
    if (Perpendicular(o[2] - o[1], a[1]).norm() <= kLengthToleranceM ||
        Perpendicular(wrist_center - o[2], a[1]).norm() <= kLengthToleranceM) return false;

    wrist_to_tool = RotationOf(home.end_effector).transpose() *
                    (TranslationOf(home.end_effector) - wrist_center);
    return true;
  }
};

class Solver {
 public:
  Solver(const ArmModel<6>& model, const Transform& target, const JointVector<6>& seed,
         bool enforce_limits, Scalar position_tolerance, Scalar orientation_tolerance)
      : model_(model), target_(target), seed_(seed), enforce_limits_(enforce_limits),
        position_tolerance_(position_tolerance), orientation_tolerance_(orientation_tolerance) {}

  bool Solve(JointVector<6>& position, PoseError& error) {
    if (!geometry_.Configure(model_)) return false;
    const auto& a = geometry_.home.joint_axis_world;
    const auto& o = geometry_.home.joint_origin_world;
    const Vec3 target_wrist = TranslationOf(target_) - RotationOf(target_) * geometry_.wrist_to_tool;
    const Vec3 shoulder_delta = target_wrist - o[0];
    const Vec3 radial = Perpendicular(shoulder_delta, a[0]);
    // Undo J1 so the wrist has the same axial coordinate along J2 as at home.
    const Angles shoulders = SolveTrig(dot(a[1], radial), dot(a[1], cross(a[0], radial)),
        dot(a[1], geometry_.wrist_center - o[0] - (shoulder_delta - radial)), -seed_(0, 0));
    for (const Scalar undo_j1 : shoulders) {
      const Vec3 wrist = o[0] + RotationFromAxisAngle(a[0], undo_j1) * shoulder_delta;
      SolveElbow(-undo_j1, wrist);
    }
    if (!best_error_.valid) return false;
    position = best_position_;
    error = best_error_;
    return true;
  }

 private:
  bool Fit(int index, Scalar angle, JointVector<6>& q) const {
    return FitAngle(angle, seed_(index, 0), model_.Joint(index).limits, enforce_limits_, q(index, 0));
  }

  void SolveElbow(Scalar j1, const Vec3& wrist) {
    const auto& o = geometry_.home.joint_origin_world;
    const Vec3& axis = geometry_.home.joint_axis_world[1];
    const Vec3 upper = Perpendicular(o[2] - o[1], axis);
    const Vec3 forearm = Perpendicular(geometry_.wrist_center - o[2], axis);
    const Vec3 planar_target = Perpendicular(wrist - o[1], axis);
    // Law of cosines on the plane normal to the parallel J2 and J3 axes.
    const Scalar cosine_term = (dot(planar_target, planar_target) - dot(upper, upper) -
                                dot(forearm, forearm)) * 0.5f;
    const Angles elbows = SolveTrig(dot(upper, forearm), dot(upper, cross(axis, forearm)),
                                   cosine_term, seed_(2, 0) * geometry_.elbow_sign);
    JointVector<6> q{};
    if (!Fit(0, j1, q)) return;
    for (const Scalar elbow : elbows) {
      if (!Fit(2, elbow * geometry_.elbow_sign, q)) continue;
      const Vec3 arm = upper + RotationFromAxisAngle(axis, elbow) * forearm;
      const Scalar j2 = arm.norm() > kLengthToleranceM ? AngleAbout(axis, arm, planar_target) : seed_(1, 0);
      if (Fit(1, j2, q)) SolveWrist(q);
    }
  }

  Angles WristMiddleAngles(const Vec3& a, const Vec3& b, const Vec3& c,
                           const Vec3& target_axis) const {
    const Vec3 radial = Perpendicular(c, b);
    const Scalar cosine = dot(a, radial);
    const Scalar sine = dot(a, cross(b, radial));
    if (std::abs(dot(a, b)) > kAxisTolerance || std::abs(dot(c, b)) > kAxisTolerance) {
      return SolveTrig(cosine, sine, dot(a, target_axis - (c - radial)), seed_(4, 0));
    }
    // Near wrist alignment, acos(dot) loses the small angle in float.
    const Scalar phase = std::atan2(sine, cosine);
    const Scalar offset = std::atan2(cross(a, target_axis).norm(), dot(a, target_axis));
    return {{phase + offset, phase - offset}, 2};
  }

  void SolveWrist(JointVector<6> q) {
    Transform prefix = model_.BaseTransform();
    for (int i = 0; i < 3; ++i) {
      const auto& joint = model_.Joint(i);
      prefix = prefix * joint.parent_to_joint * kinematics::internal::MakeJointMotion(joint, q(i, 0));
    }
    const Rotation arm_rotation = RotationOf(prefix) * RotationOf(geometry_.home.link_frame[2]).transpose();
    const auto& home_axis = geometry_.home.joint_axis_world;
    const Vec3 a = arm_rotation * home_axis[3];
    const Vec3 b = arm_rotation * home_axis[4];
    const Vec3 c = arm_rotation * home_axis[5];
    const Rotation desired = RotationOf(target_) * (arm_rotation * RotationOf(geometry_.home.end_effector)).transpose();
    const Vec3 target_axis = desired * c;
    // J6 leaves c fixed and J4 leaves the projection onto a fixed.
    const Angles middle = WristMiddleAngles(a, b, c, target_axis);
    for (const Scalar j5 : middle) {
      if (!Fit(4, j5, q)) continue;
      const Rotation r5 = RotationFromAxisAngle(b, q(4, 0));
      const Vec3 after_j5 = r5 * c;
      if (Perpendicular(after_j5, a).norm() <= 1.0e-5f &&
          Perpendicular(target_axis, a).norm() <= 1.0e-5f) {
        SolveSingularWrist(a, r5 * cross(c, b), r5, desired, dot(a, after_j5) < 0.0f ? -1.0f : 1.0f, q);
      }
      const Scalar j4 = AngleAbout(a, after_j5, target_axis);
      if (!Fit(3, j4, q)) continue;
      const Rotation partial = RotationFromAxisAngle(a, q(3, 0)) * r5;
      const Vec3 reference = cross(c, b);
      if (Fit(5, AngleAbout(c, reference, partial.transpose() * desired * reference), q)) Consider(q);
    }
  }

  void SolveSingularWrist(const Vec3& a, const Vec3& reference, const Rotation& r5,
                         const Rotation& desired, Scalar sign, JointVector<6> q) {
    // At wrist singularity only q4 + sign*q6 is observable. Choose the
    // nearest feasible split for each neighboring equivalent combined angle.
    const Scalar combined = AngleAbout(a, reference, desired * r5.transpose() * reference);
    Scalar low4, high4, low6, high6;
    Bounds(3, 1.0f, low4, high4);
    Bounds(5, sign, low6, high6);
    const Scalar ideal = seed_(3, 0) + sign * seed_(5, 0);
    const Scalar min_turn = std::ceil((low4 + low6 - combined) / kTwoPi);
    const Scalar max_turn = std::floor((high4 + high6 - combined) / kTwoPi);
    if (min_turn > max_turn) return;
    const Scalar near_turn = (ideal - combined) / kTwoPi;
    for (const Scalar turn : {std::floor(near_turn), std::ceil(near_turn)}) {
      const Scalar sum = combined + std::clamp(turn, min_turn, max_turn) * kTwoPi;
      const Scalar low = std::max(low4, sum - high6);
      const Scalar high = std::min(high4, sum - low6);
      if (low > high) continue;
      q(3, 0) = std::clamp((sum + seed_(3, 0) - sign * seed_(5, 0)) * 0.5f, low, high);
      q(5, 0) = sign * (sum - q(3, 0));
      Consider(q);
    }
  }

  void Bounds(int index, Scalar sign, Scalar& low, Scalar& high) const {
    const auto& limits = model_.Joint(index).limits;
    if (!enforce_limits_ || !limits.position_enabled) {
      low = -std::numeric_limits<Scalar>::infinity();
      high = -low;
      return;
    }
    low = sign > 0.0f ? limits.position_min : -limits.position_max;
    high = sign > 0.0f ? limits.position_max : -limits.position_min;
  }

  void Consider(const JointVector<6>& q) {
    if (!IsJointVectorFinite(q)) return;
    if (enforce_limits_) {
      for (int i = 0; i < 6; ++i) {
        const auto& limit = model_.Joint(i).limits;
        if (limit.position_enabled &&
            (q(i, 0) < limit.position_min || q(i, 0) > limit.position_max)) return;
      }
    }
    const auto delta = q - seed_;
    const Scalar distance = dot(delta, delta);
    if (distance >= best_distance_) return;
    const PoseError error = ComputePoseError(target_, ForwardKinematics(model_, q));
    if (!error.valid || error.position_norm > position_tolerance_ ||
        error.orientation_norm > orientation_tolerance_) return;
    best_distance_ = distance;
    best_position_ = q;
    best_error_ = error;
  }

  const ArmModel<6>& model_;
  const Transform& target_;
  const JointVector<6>& seed_;
  bool enforce_limits_;
  Scalar position_tolerance_;
  Scalar orientation_tolerance_;
  Geometry geometry_{};
  Scalar best_distance_ = std::numeric_limits<Scalar>::infinity();
  JointVector<6> best_position_{};
  PoseError best_error_{};
};

}  // namespace internal
}  // namespace mr::robotics::arm::kinematics::spherical_wrist
