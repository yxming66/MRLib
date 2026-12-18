#pragma once

#include <algorithm>
#include <array>
#include <cmath>

#include "component/trajectory/quintic_blend.hpp"
#include "../model/arm_model.hpp"
#include "joint_planner.hpp"

namespace mr::robotics::arm::planning {

// 速度前馈叠加位置修正，各轴共用缩放比例，并在关节限位前预留制动距离。
template <int DoF>
JointPlanSample<DoF> TrackMovingJointTarget(const ArmModel<DoF>& model,
    const JointPlanSample<DoF>& start, const JointVector<DoF>& goal,
    const JointVector<DoF>& feedforward, Scalar dt_s) {
  JointPlanSample<DoF> sample;
  if (!(dt_s > 0.0f)) return sample;
  constexpr double kCorrectionGain = 10.0;
  std::array<double, DoF> q{}, v{}, desired{}, minimum{}, maximum{};
  double velocity_scale = 1.0;
  for (int i = 0; i < DoF; ++i) {
    const auto& limit = model.Joint(i).limits;
    q[i] = start.position[i][0];
    v[i] = start.velocity[i][0];
    desired[i] = feedforward[i][0] + kCorrectionGain * (goal[i][0] - q[i]);
    if (std::fabs(desired[i]) > limit.max_velocity)
      velocity_scale = std::min(velocity_scale, limit.max_velocity / std::fabs(desired[i]));
    const double a_dt = static_cast<double>(limit.max_acceleration) * dt_s;
    minimum[i] = std::max(-static_cast<double>(limit.max_velocity), v[i] - a_dt);
    maximum[i] = std::min(static_cast<double>(limit.max_velocity), v[i] + a_dt);
    if (limit.position_enabled) {
      // q_next = q + (v + v_next) dt / 2. 下一拍位置加上制动距离也不能越界。
      const double braking_acceleration = 0.9 * limit.max_acceleration;
      const auto bound = [&](double distance, double outward_v) {
        const double remaining = distance - outward_v * dt_s * 0.5;
        if (remaining <= 0.0) return 2.0 * remaining / dt_s;
        const double half = braking_acceleration * dt_s * 0.5;
        return (2.0 * braking_acceleration * remaining) /
               (std::sqrt(half * half + 2.0 * braking_acceleration * remaining) + half);
      };
      minimum[i] = std::max(minimum[i], -bound(q[i] - limit.position_min, -v[i]));
      maximum[i] = std::min(maximum[i], bound(limit.position_max - q[i], v[i]));
    }
    if (minimum[i] > maximum[i]) return sample;
  }

  double lower = 0.0, upper = 1.0;
  for (int i = 0; i < DoF; ++i) {
    const double delta = desired[i] * velocity_scale - v[i];
    if (delta == 0.0) {
      if (v[i] < minimum[i] || v[i] > maximum[i]) upper = -1.0;
      continue;
    }
    const double lo = (minimum[i] - v[i]) / delta;
    const double hi = (maximum[i] - v[i]) / delta;
    lower = std::max(lower, std::min(lo, hi));
    upper = std::min(upper, std::max(lo, hi));
  }
  for (int i = 0; i < DoF; ++i) {
    // 接近限位时，优先满足各轴制动约束。
    const double request = lower <= upper ? v[i] + upper * (desired[i] * velocity_scale - v[i])
                                          : desired[i] * velocity_scale;
    const double next_v = std::clamp(request, minimum[i], maximum[i]);
    const auto& limit = model.Joint(i).limits;
    sample.position[i][0] = static_cast<Scalar>(q[i] + (v[i] + next_v) * dt_s * 0.5);
    sample.velocity[i][0] = static_cast<Scalar>(next_v);
    sample.acceleration[i][0] = std::clamp(static_cast<Scalar>((next_v - v[i]) / dt_s),
                                           -limit.max_acceleration, limit.max_acceleration);
  }
  sample.valid = true;
  return sample;
}

template <int DoF>
class QuinticJointPlanner {
 public:
  // 静止到静止：只传起点和终点位置，两端速度、加速度均为零。
  bool TryConfigure(const ArmModel<DoF>& model, const JointVector<DoF>& start_position,
                    const JointVector<DoF>& goal, Scalar dt_s) {
    JointPlanSample<DoF> start{};
    start.position = start_position;
    return TryConfigure(model, start, goal, dt_s);
  }

  // 运动中重规划：继承当前的位置、速度和加速度，到达目标时速度和加速度均为零。
  // dt_s 为控制周期，也是候选时长的下限。所有关节共用同一段时长。
  bool TryConfigure(const ArmModel<DoF>& model, const JointPlanSample<DoF>& start,
                    const JointVector<DoF>& goal, Scalar dt_s) {
    if (!std::isfinite(dt_s) || dt_s <= 0) return false;
    // 静止起停公式仅提供初值，每次尝试都要对各轴整段轨迹做限幅检查。
    double duration = dt_s;
    for (int i = 0; i < DoF; ++i) {
      const auto& limits = model.Joint(i).limits;
      const double distance = static_cast<double>(goal[i][0]) - start.position[i][0];
      duration = std::fmax(duration, mr::comp::traj::quintic_blend_duration_from_limits(
          distance, limits.max_velocity, limits.max_acceleration));
      duration = std::fmax(duration, std::fabs(start.velocity[i][0]) / limits.max_acceleration);
    }

    // 每次先把公共时长向上对齐到控制周期，再用同一时长重算全部关节。
    // 任一轴越限都要整组重试，不能单独延长某个关节的轨迹。
    std::array<mr::comp::traj::QuinticBernstein, DoF> curves{};
    for (int attempt = 0; attempt < 9; ++attempt, duration *= 1.25) {
      const double shared_duration = std::ceil(duration / dt_s) * dt_s;
      bool feasible = true;
      for (int i = 0; i < DoF && feasible; ++i) {
        const auto& limits = model.Joint(i).limits;
        auto& curve = curves[i];
        feasible = curve.Configure(
            {start.position[i][0], start.velocity[i][0], start.acceleration[i][0]},
            {goal[i][0], 0.0, 0.0}, shared_duration) &&
            (!limits.position_enabled || curve.WithinPosition(limits.position_min, limits.position_max)) &&
            curve.WithinLimits(limits.max_velocity, limits.max_acceleration);
      }
      if (!feasible) continue;
      curves_ = curves;
      duration_ = shared_duration;
      elapsed_ = 0.0;
      return true;
    }
    return false;  // 未找到可行时长，保留上一段轨迹。
  }

  JointPlanSample<DoF> Advance(Scalar dt_s) {
    JointPlanSample<DoF> sample;
    if (duration_ <= 0.0 || !std::isfinite(dt_s) || dt_s < 0) return sample;
    // 每拍只推进一次公共时钟，所有关节同时采样、同时结束。
    elapsed_ = std::fmin(duration_, elapsed_ + dt_s);
    sample.valid = true;
    sample.finished = elapsed_ >= duration_;
    for (int i = 0; i < DoF; ++i) {
      const auto axis = curves_[i].Sample(elapsed_);
      if (!axis.valid) return {};
      sample.position[i][0] = static_cast<Scalar>(axis.position);
      sample.velocity[i][0] = static_cast<Scalar>(axis.velocity);
      sample.acceleration[i][0] = static_cast<Scalar>(axis.acceleration);
    }
    sample.time_from_start_s = static_cast<Scalar>(elapsed_);
    return sample;
  }

 private:
  std::array<mr::comp::traj::QuinticBernstein, DoF> curves_{};
  double duration_ = 0.0;
  double elapsed_ = 0.0;
};

}
