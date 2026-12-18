#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

#include "component/math/range_limits.hpp"
#include "forward_kinematics.hpp"
#include "pose_error.hpp"

namespace mr::robotics::arm::kinematics::spherical_wrist {

namespace internal {
using mr::component::math::kPi;
using mr::component::math::kTwoPi;
using mr::component::math::matrix::dot;
using mr::component::math::vector3f::cross;
using mr::component::math::vector3f::angle_about_axis;
using mr::component::math::fit_periodic_angle;
using mr::component::math::vector3f::perpendicular;
using mr::robotics::core::RotationFromAxisAngle;
using mr::robotics::core::RotationOf;
using mr::robotics::core::TranslationOf;

constexpr Scalar kAxisTolerance = 1.0e-5f;
constexpr Scalar kLengthToleranceM = 1.0e-5f;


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

    if (perpendicular(wrist_center - o[4], a[4]).norm() > kLengthToleranceM ||
        perpendicular(wrist_center - o[5], a[5]).norm() > kLengthToleranceM) return false;
    if (perpendicular(o[2] - o[1], a[1]).norm() <= kLengthToleranceM ||
        perpendicular(wrist_center - o[2], a[1]).norm() <= kLengthToleranceM) return false;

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

    /*
      令s=target_wrist - o[0]=s⊥ + s∥
      s'(θ) = R(s⊥ + s∥) = R s⊥ + R s∥ = R(a₀,θ)s⊥ + s∥
      由rodrigues，R(a,θ)v = v·cosθ + (a×v)·sinθ + a·(a·v)·(1−cosθ)
      s'(θ) = s⊥·cosθ + (a₀×s⊥)·sinθ + s∥ (1)
      由约束，a[1]·s'(θ)=a[1]·(wrist_center - o[0])=d (2)
      由(1)(2)得：
        a₁ · [ cosθ·s⊥ + sinθ·(a₀×s⊥) + s∥ ] = a₁ · w => cosθ·(a₁·s⊥) + sinθ·(a₁·(a₀×s⊥)) + (a₁·s∥) = a₁·w
        =>cosθ·(a₁·s⊥) + sinθ·(a₁·(a₀×s⊥)) = a₁·w − a₁·s∥ = a₁·(w − s∥)
        得A=a₁·s⊥, B=a₁·(a₀×s⊥), C=a₁·(w − s∥)
      解A*cosθ + B*sinθ = C，即r·cos(θ − φ)=C
        r = √(A² + B²); ratio = C / r; φ = atan2(B, A) offset = acos(ratio)
        θ = φ ± offset
        */
    const Vec3 target_wrist = TranslationOf(target_) - RotationOf(target_) * geometry_.wrist_to_tool;
    const Vec3 shoulder_delta = target_wrist - o[0];
    const Vec3 radial = perpendicular(shoulder_delta, a[0]);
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
    const JointLimits& limits = model_.Joint(index).limits;
    return fit_periodic_angle(angle, seed_(index, 0), limits.position_min, limits.position_max,
                               enforce_limits_ && limits.position_enabled, q(index, 0));
  }

  void SolveElbow(Scalar j1, const Vec3& wrist) {
    /*
    upper（J2toJ3，大臂向量）forearm (J3toWrist，小臂向量) planar_target (J2toWrist，平面目标向量)
    arm=upper+forearm
    设转elbows后，arm与planar_target重合,即求解elbows
    ||arm`||= ||planar_target|| ----(1)
    arm`= upper + R*forearm => ||arm`||² = ||upper||² + ||forearm||² + 2*upper*R(a1,elbows)*forearm ----(2)
    (2)代入（1）=>upper*R(a1,elbows)*forearm = (||planar_target||² - ||upper||² - ||forearm||²)/2
    由rodrigues，R(a,θ)v = v·cosθ + (a×v)·sinθ + a·(a·v)·(1−cosθ) => R(a1,elbows)*forearm=cos(elbows)*forearm + sin(elbows)*(a1×forearm)

    得：upper*(cos(elbows)*forearm + sin(elbows)*(a1×forearm)) = (||planar_target||² - ||upper||² - ||forearm||²)/2
    A=upper*forearm, B=upper*(a1×forearm), C=(||planar_target||² - ||upper||² - ||forearm||²)/2
    */
    const auto& o = geometry_.home.joint_origin_world;
    const Vec3& axis = geometry_.home.joint_axis_world[1];
    const Vec3 upper = perpendicular(o[2] - o[1], axis);
    const Vec3 forearm = perpendicular(geometry_.wrist_center - o[2], axis);
    const Vec3 planar_target = perpendicular(wrist - o[1], axis);
    const Scalar cosine_term = (dot(planar_target, planar_target) - dot(upper, upper) -
                                dot(forearm, forearm)) * 0.5f;
    const Angles elbows = SolveTrig(dot(upper, forearm), dot(upper, cross(axis, forearm)),
                                   cosine_term, seed_(2, 0) * geometry_.elbow_sign);
    JointVector<6> q{};
    if (!Fit(0, j1, q)) return;
    //选择肘部解，求解j2
    for (const Scalar elbow : elbows) {
      if (!Fit(2, elbow * geometry_.elbow_sign, q)) continue;
      const Vec3 arm = upper + RotationFromAxisAngle(axis, elbow) * forearm;
      const Scalar j2 = arm.norm() > kLengthToleranceM ? angle_about_axis(axis, arm, planar_target) : seed_(1, 0);

      if (Fit(1, j2, q)) SolveWrist(q);
    }
  }

  void SolveWrist(JointVector<6> q) {
    Transform prefix = model_.BaseTransform();
    for (int i = 0; i < 3; ++i) {
      const auto& joint = model_.Joint(i);
      prefix = prefix * joint.parent_to_joint * kinematics::internal::MakeJointMotion(joint, q(i, 0));
    }
    /*
    Rdesired = Rtarget*(Rarm*Rhome_end)^T = Ra(q4)*Rb(q5)*Rc(q6)-----(1)
    target_axis = Rdesired*c-----(2)
    令 Ra(q4)*Rb(q5)*c = target_axis。J4 绕 a 旋转不改变向量在 a 方向上的投影：
      a·[Ra(q4)*Rb(q5)*c] = a·Rb(q5)*c = a·target_axis-----(3)
    由 Rodrigues（b 为单位轴）：
      Rb(q5)*c = c*cos(q5) + (b×c)*sin(q5) + b*(b·c)*(1−cos(q5))-----(4)
    由(3),(4)得：
      a·[c*cos(q5) + (b×c)*sin(q5) + b*(b·c)*(1−cos(q5))] = a·target_axis
      => cos(q5)*(a·c) + sin(q5)*a·(b×c)
         + (1−cos(q5))*(a·b)*(b·c) = a·target_axis
      => cos(q5)*(a·c − (a·b)*(b·c)) + sin(q5)*a·(b×c)
         = a·target_axis − (a·b)*(b·c)
    用 a,b,c 表示的系数为：
      A = a·c − (a·b)*(b·c)
      B = a·(b×c)
      C = a·target_axis − (a·b)*(b·c)
    令 radial = perpendicular(c, b) = c − b*(b·c)，则：
      A = a·c − (a·b)*(b·c) = a·(c − b*(b·c)) = a·radial = cosine
      B = a·(b×c) = a·(b×radial)                 // b×radial = b×c，因 b×b = 0
      C = a·target_axis − (a·b)*(b·c)
        = a·(target_axis − b*(b·c))
        = a·(target_axis − (c − radial))
    由 A*cos(q5) + B*sin(q5) = C 解出 q5：
    */
    const Rotation arm_rotation = RotationOf(prefix) * RotationOf(geometry_.home.link_frame[2]).transpose();
    const auto& home_axis = geometry_.home.joint_axis_world;
    const Vec3 a = arm_rotation * home_axis[3];
    const Vec3 b = arm_rotation * home_axis[4];
    const Vec3 c = arm_rotation * home_axis[5];
    const Rotation desired = RotationOf(target_) * (arm_rotation * RotationOf(geometry_.home.end_effector)).transpose();
    const Vec3 target_axis = desired * c;
    const Vec3 radial = perpendicular(c, b);
    const Scalar cosine = dot(a, radial);
    const Scalar sine = dot(a, cross(b, radial));
    Angles middle;
    /* 非正交球形腕 */
    if (std::abs(dot(a, b)) > kAxisTolerance || std::abs(dot(c, b)) > kAxisTolerance) {
      middle = SolveTrig(cosine, sine, dot(a, target_axis - (c - radial)), seed_(4, 0));
    } else {
      /* 正交球形腕：a·b≈0 且 c·b≈0，因此 radial = perpendicular(c,b) ≈ c。
         设 φ 为垂直于 b 的平面内从 c 到 a 的夹角，则：a=cosφ·c+sinφ·(b×c)
           cosine = a·radial = a·c = ||a||*||c||*cosφ = cosφ
           sine   = a·(b×radial) = (cosφ*c + sinφ*(b×c))·(bxc) = sinφ
           phase  = atan2(sine, cosine) = φ
         设 ψ 为 a 与 target_axis 的夹角，则：
           dot(a, target_axis) = cosψ
           |a×target_axis| = |sinψ|
           offset = atan2(|a×target_axis|, a·target_axis) = ψ
         由 a·Rb(q5)c = a·target_axis，且 a·b≈0、b·c≈0，方程化为：
           cos(q5 − φ) = cosψ
         => q5 − φ = ±ψ
         => q5 = φ ± ψ = phase ± offset
         得到两个腕部候选解；
         用 atan2 计算 φ、ψ，避免目标轴接近 a 或 -a 时，
         acos(dot) 在 cos≈±1 附近丢失小角度精度。 */
      const Scalar phase = std::atan2(sine, cosine);
      const Scalar offset = std::atan2(cross(a, target_axis).norm(), dot(a, target_axis));
      middle = {{phase + offset, phase - offset}, 2};
    }

    for (const Scalar j5 : middle) {
      if (!Fit(4, j5, q)) continue;
      const Rotation r5 = RotationFromAxisAngle(b, q(4, 0));
      const Vec3 after_j5 = r5 * c;
      if (perpendicular(after_j5, a).norm() <= 1.0e-5f &&
          perpendicular(target_axis, a).norm() <= 1.0e-5f) {
        SolveSingularWrist(a, r5 * cross(c, b), r5, desired, dot(a, after_j5) < 0.0f ? -1.0f : 1.0f, q);
      }
      const Scalar j4 = angle_about_axis(a, after_j5, target_axis);
      if (!Fit(3, j4, q)) continue;
      const Rotation partial = RotationFromAxisAngle(a, q(3, 0)) * r5;
      const Vec3 reference = cross(c, b);
      if (Fit(5, angle_about_axis(c, reference, partial.transpose() * desired * reference), q)) Consider(q);
    }
  }

  void SolveSingularWrist(const Vec3& a, const Vec3& reference, const Rotation& r5,
                         const Rotation& desired, Scalar sign, JointVector<6> q) {
    /* 奇异点自由度退化，只能求出 q4 + sign*q6。为每个相邻的等效组合角度选择最近的可行分割。 */
    const Scalar combined = angle_about_axis(a, reference, desired * r5.transpose() * reference);
    const auto joint_bounds = [this](int index, Scalar bound_sign,
                                     Scalar& low, Scalar& high) {
      const auto& limits = model_.Joint(index).limits;
      if (!enforce_limits_ || !limits.position_enabled) {
        low = -std::numeric_limits<Scalar>::infinity();
        high = -low;
        return;
      }
      low = bound_sign > 0.0f ? limits.position_min : -limits.position_max;
      high = bound_sign > 0.0f ? limits.position_max : -limits.position_min;
    };
    Scalar low4, high4, low6, high6;
    joint_bounds(3, 1.0f, low4, high4);
    joint_bounds(5, sign, low6, high6);
    const Scalar ideal = seed_(3, 0) + sign * seed_(5, 0);
    /* low4 + low6 ≤ combined + 2π·turn ≤ high4 + high6 
       => kmin=ceil((low4 + low6 - combined) / 2π), kmax=floor((high4 + high6 - combined) / 2π) */
    const Scalar min_turn = std::ceil((low4 + low6 - combined) / kTwoPi);
    const Scalar max_turn = std::floor((high4 + high6 - combined) / kTwoPi);
    if (min_turn > max_turn) return;
    const Scalar near_turn = (ideal - combined) / kTwoPi;
    for (const Scalar turn : {std::floor(near_turn), std::ceil(near_turn)}) {
      const Scalar sum = combined + std::clamp(turn, min_turn, max_turn) * kTwoPi;
      const Scalar low = std::max(low4, sum - high6);
      const Scalar high = std::min(high4, sum - low6);
      if (low > high) continue;
      /* 在q4+sign·q6=sum约束下，选取当(q4-seed4)²+(q6-seed6)²最小时的解。
        有q6=sum-q4/sign，代入得(q4-seed4)²+(sum-q4/sign-seed6)²
        对q4求导，令导数为0，得q4=sum+seed4-sign·seed6/2  */
      q(3, 0) = std::clamp((sum + seed_(3, 0) - sign * seed_(5, 0)) * 0.5f, low, high);
      q(5, 0) = sign * (sum - q(3, 0));
      Consider(q);
    }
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
