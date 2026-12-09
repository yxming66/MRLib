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

// Rest-to-rest blend. Convert to axis units with q = start + distance * s,
// v = distance * ds and a = distance * dds. Both endpoint derivatives are zero.
// Time is in seconds. Zero duration denotes an instantaneous completed segment
// at t >= 0 and should be used for zero travel.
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
