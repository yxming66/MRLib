#pragma once
#include <cmath>
#include <cstdint>

namespace mr::component::analysis {
struct StepMetrics {
  uint32_t samples = 0;
  double peak = 0, peak_time_s = 0, overshoot_percent = 0;
  double rise_time_s = 0;      // 首次越过 10% 到 90% 的采样时间差。
  double settling_time_s = 0;  // 最近一次连续进入容差带的起点。
  double steady_error = 0;     // 目标减去本次连续带内样本的均值。
  bool rose = false, settled = false;
};

class StepResponse final {
 public:
  bool Start(float initial, float target, float sample_hz,
             float tolerance = 0.02f, uint32_t dwell_samples = 10) {
    *this = {};
    if (!std::isfinite(initial) || !std::isfinite(target) || initial == target ||
        !std::isfinite(sample_hz) || sample_hz <= 0 || !(tolerance > 0 && tolerance < 1) ||
        !dwell_samples) return false;
    target_ = target;
    span_ = double(target) - initial;
    period_ = 1.0 / sample_hz;
    tolerance_ = tolerance;
    dwell_ = dwell_samples;
    return true;
  }

  bool Add(float measured) {
    if (!dwell_ || result_.samples == UINT32_MAX || !std::isfinite(measured)) return false;
    auto& r = result_;
    const double t = r.samples * period_;
    const double error = target_ - measured;
    const double progress = 1.0 - error / span_;  // 同时处理正、负阶跃。
    if (!r.samples || (double(measured) - r.peak) / span_ > 0) {
      r.peak = measured;
      r.peak_time_s = t;
      r.overshoot_percent = progress > 1 ? (progress - 1) * 100 : 0;
    }
    if (!crossed_ && progress >= 0.1) { crossed_ = true; t10_ = t; }
    if (!r.rose && progress >= 0.9) { r.rose = true; r.rise_time_s = t - t10_; }
    if (std::fabs(error / span_) <= tolerance_) {
      if (!in_band_) r.settling_time_s = t;
      ++in_band_;
      r.steady_error += (error - r.steady_error) / in_band_;
      r.settled = in_band_ >= dwell_;
    } else {
      in_band_ = 0;
      r.steady_error = r.settling_time_s = 0;
      r.settled = false;
    }
    ++r.samples;
    return true;
  }
  const StepMetrics& metrics() const { return result_; }

 private:
  StepMetrics result_{};
  double target_ = 0, span_ = 0, period_ = 0, tolerance_ = 0;
  double t10_ = 0;                   // 首次到达 10% 的时间。
  uint32_t dwell_ = 0, in_band_ = 0;  // 所需及当前连续带内点数。
  bool crossed_ = false;
};
}  // namespace mr::component::analysis
