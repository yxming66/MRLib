#pragma once

#include <cmath>

namespace mr::comp::traj {

struct QuinticBlendSample {
  double s = 0.0;    // Normalized progress in [0, 1].
  double ds = 0.0;   // Progress derivative, 1/s.
  double dds = 0.0;  // Progress second derivative, 1/s^2.
  bool finished = false;
  bool valid = false;
};

//
// 这是五次 Bernstein 曲线在 p0=p1=p2=0、p3=p4=p5=1 时的退化形式：
//   s(u)  = 10u^3 - 15u^4 + 6u^5
//   s'(u) = 30u^2(1-u)^2        // 峰值 1.875 = 15/8
//   s''(u)= 60u(1-u)(1-2u)      // 峰值 10/sqrt(3) ≈ 5.7735
// 因此最短时间取速度和加速度两条约束的较大值。
inline QuinticBlendSample sample_quintic_blend(double elapsed, double duration) {
  QuinticBlendSample sample;
  if (!std::isfinite(elapsed) || !std::isfinite(duration) || duration < 0.0) return sample;

  sample.valid = true;
  if (elapsed >= duration) {
    sample.s = 1.0;
    sample.finished = true;
    return sample;
  }
  if (elapsed <= 0.0) return sample;

  const double u = elapsed / duration;
  const double remaining = 1.0 - u;
  sample.s = std::fmin(1.0, u * u * u * (10.0 + u * (-15.0 + 6.0 * u)));
  sample.ds = 30.0 * u * u * remaining * remaining / duration;
  sample.dds = 60.0 * u * remaining * (1.0 - 2.0 * u) / duration / duration;
  if (!std::isfinite(sample.ds) || !std::isfinite(sample.dds)) return {};
  return sample;
}

// Minimum duration for the specified signed travel and positive axis limits.
// Use the maximum of the returned durations to synchronize several axes.
// Returns -1 for invalid inputs or a duration outside the representable range.
inline double quintic_blend_duration_from_limits(double distance, double max_velocity,
                                                 double max_acceleration) {
  if (!std::isfinite(distance) || !std::isfinite(max_velocity) ||
      !std::isfinite(max_acceleration) || max_velocity <= 0.0 || max_acceleration <= 0.0) {
    return -1.0;
  }

  constexpr double kPeakSpeed = 1.875;             // 15/8
  constexpr double kPeakAcceleration = 5.773502691896258;  // 10/sqrt(3)
  const double travel = std::fabs(distance);
  const double speed_time = kPeakSpeed * (travel / max_velocity);
  const double accel_time = std::sqrt(kPeakAcceleration) *
                            (std::sqrt(travel) / std::sqrt(max_acceleration));
  const double duration = std::fmax(speed_time, accel_time);
  return std::isfinite(duration) ? duration : -1.0;
}

}  // namespace mr::comp::traj
