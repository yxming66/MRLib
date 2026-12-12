#pragma once

#include <algorithm>
#include <array>
#include <cmath>

#include "component/trajectory/quintic_blend.hpp"
#include "../model/arm_model.hpp"
#include "joint_planner.hpp"

namespace mr::robotics::arm::planning {

// Velocity feedforward plus position correction, using a shared velocity and
// acceleration scale. Reserve enough distance to brake at a joint limit.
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
      // q_next = q + (v + v_next) dt / 2. Keep q_next plus its braking distance inside.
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
    // Near a limit the required braking can conflict with shared scaling.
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

// The axes share one duration. Each new goal preserves the outgoing q, dq and ddq.
template <int DoF>
class QuinticJointPlanner {
 public:
  bool TryConfigure(const ArmModel<DoF>& model, const JointPlanSample<DoF>& start,
                    const JointVector<DoF>& goal, Scalar dt_s) {
    double duration = dt_s;
    for (int i = 0; i < DoF; ++i) {
      const auto& limits = model.Joint(i).limits;
      const double distance = static_cast<double>(goal[i][0]) - start.position[i][0];
      duration = std::fmax(duration, mr::comp::traj::quintic_blend_duration_from_limits(
          distance, limits.max_velocity, limits.max_acceleration));
      duration = std::fmax(duration, std::fabs(start.velocity[i][0]) / limits.max_acceleration);
    }

    std::array<std::array<double, 6>, DoF> control{};
    for (int attempt = 0; attempt < 9; ++attempt, duration *= 1.25) {
      bool feasible = true;
      for (int i = 0; i < DoF && feasible; ++i) {
        const auto& limits = model.Joint(i).limits;
        const double q = start.position[i][0];
        const double v = start.velocity[i][0] * duration;
        const double a = start.acceleration[i][0] * duration * duration;
        const double end = goal[i][0];
        auto& p = control[i];
        p = {q, q + v / 5.0, q + 2.0 * v / 5.0 + a / 20.0, end, end, end};
        const auto velocity = Derivative(p, duration);
        const auto acceleration = Derivative(velocity, duration);
        feasible = (!limits.position_enabled || Within(p, limits.position_min, limits.position_max)) &&
                   Within(velocity, -limits.max_velocity, limits.max_velocity) &&
                   Within(acceleration, -limits.max_acceleration, limits.max_acceleration);
      }
      if (!feasible) continue;
      control_ = control;
      duration_ = duration;
      elapsed_ = 0.0;
      return true;
    }
    return false;  // Leave the previous feasible segment intact.
  }

  JointPlanSample<DoF> Advance(Scalar dt_s) {
    JointPlanSample<DoF> sample;
    if (duration_ <= 0.0) return sample;
    elapsed_ = std::fmin(duration_, elapsed_ + dt_s);
    sample.valid = true;
    sample.finished = elapsed_ >= duration_;
    const double t = elapsed_ / duration_;
    for (int i = 0; i < DoF; ++i) {
      const auto& p = control_[i];
      sample.position[i][0] = static_cast<Scalar>(sample.finished ? p.back() : Evaluate(p, t));
      if (sample.finished) continue;
      const auto velocity = Derivative(p, duration_);
      sample.velocity[i][0] = static_cast<Scalar>(Evaluate(velocity, t));
      sample.acceleration[i][0] = static_cast<Scalar>(Evaluate(Derivative(velocity, duration_), t));
    }
    sample.time_from_start_s = static_cast<Scalar>(elapsed_);
    return sample;
  }

 private:
  template <std::size_t N>
  static std::array<double, N - 1> Derivative(const std::array<double, N>& p, double duration) {
    std::array<double, N - 1> derivative{};
    for (std::size_t i = 0; i + 1 < N; ++i) derivative[i] = (p[i + 1] - p[i]) * ((N - 1) / duration);
    return derivative;
  }

  template <std::size_t N>
  static double Evaluate(std::array<double, N> p, double t) {
    const double u = 1.0 - t;
    for (std::size_t n = N - 1; n > 0; --n)
      for (std::size_t i = 0; i < n; ++i) p[i] = u * p[i] + t * p[i + 1];
    return p[0];
  }

  // Subdivide the Bernstein hull if the first bound is too conservative.
  template <std::size_t N>
  static bool Within(std::array<double, N> p, double lo, double hi, int depth = 4) {
    bool inside = true;
    for (double x : p) inside = inside && x >= lo && x <= hi;
    if (inside) return true;
    if (depth == 0 || p.front() < lo || p.front() > hi || p.back() < lo || p.back() > hi) return false;
    std::array<double, N> left{}, right{};
    left[0] = p.front();
    right[N - 1] = p.back();
    for (std::size_t n = N - 1; n > 0; --n) {
      for (std::size_t i = 0; i < n; ++i) p[i] = 0.5 * (p[i] + p[i + 1]);
      left[N - n] = p[0];
      right[n - 1] = p[n - 1];
    }
    return Within(left, lo, hi, depth - 1) && Within(right, lo, hi, depth - 1);
  }

  std::array<std::array<double, 6>, DoF> control_{};
  double duration_ = 0.0;
  double elapsed_ = 0.0;
};

}  // namespace mr::robotics::arm::planning
