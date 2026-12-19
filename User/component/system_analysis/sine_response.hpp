#pragma once
#include "component/system_analysis/excitation.hpp"

namespace mr::component::analysis {
struct SineMetrics {
  double input_amplitude = 0, output_amplitude = 0;
  double gain = 0, phase_rad = 0;  // 输出相对输入；滞后为负，主值在 [-π, π]。
};

// 对输入和输出分别拟合 a*sin(wt) + b*cos(wt) + c，允许直流偏置和非整周期窗口。
class SineResponse final {
 public:
  bool Start(float sample_hz, float frequency_hz) {
    *this = {};
    if (!std::isfinite(sample_hz) || !(frequency_hz > 0 && frequency_hz < 0.5f * sample_hz))
      return false;
    increment_ = kTau * frequency_hz / sample_hz;
    return true;
  }
  bool Add(float input, float output) {
    if (!increment_ || count_ == UINT32_MAX || !std::isfinite(input) || !std::isfinite(output))
      return false;
    const double s = std::sin(static_cast<float>(phase_));
    const double c = std::cos(static_cast<float>(phase_));
    sin_ += s; cos_ += c;
    ss_ += s*s; cc_ += c*c; sc_ += s*c;
    input_.Add(input, s, c);
    output_.Add(output, s, c);
    phase_ += increment_;
    if (phase_ >= kTau) phase_ -= kTau;
    ++count_;
    return true;
  }
  // 至少一周期和四个样本。无激励、无可辨输出或矩阵病态时不报告幅相。
  bool Measure(SineMetrics& result, double min_amplitude = 1e-7) const {
    if (count_ < 4 || count_ * increment_ < kTau * (1.0 - 1e-12) || !(min_amplitude > 0))
      return false;
    const double ss = ss_ - sin_ * sin_ / count_;
    const double cc = cc_ - cos_ * cos_ / count_;
    const double sc = sc_ - sin_ * cos_ / count_;
    const double det = ss*cc - sc*sc;
    if (det <= 1e-10 * double(count_) * count_) return false;
    const auto fit = [&](const Projection& p, double& amplitude) {
      const double ys = p.sin - p.sum * sin_ / count_;
      const double yc = p.cos - p.sum * cos_ / count_;
      const double a = (ys * cc - yc * sc) / det;
      const double b = (yc * ss - ys * sc) / det;
      amplitude = std::hypot(a, b);
      return std::atan2(b, a);
    };
    SineMetrics next;
    const double phi_in = fit(input_, next.input_amplitude);
    const double phi_out = fit(output_, next.output_amplitude);
    if (next.input_amplitude < min_amplitude || next.output_amplitude < min_amplitude) return false;
    next.gain = next.output_amplitude / next.input_amplitude;
    next.phase_rad = std::remainder(phi_out - phi_in, kTau);
    result = next;
    return true;
  }

 private:
  struct Projection {
    double sum = 0, sin = 0, cos = 0;
    void Add(double y, double s, double c) { sum += y; sin += y*s; cos += y*c; }
  } input_{}, output_{};
  double phase_ = 0, increment_ = 0;
  double sin_ = 0, cos_ = 0, ss_ = 0, cc_ = 0, sc_ = 0;  // 消去常数项前的基函数累积量。
  uint32_t count_ = 0;
};
}  // namespace mr::component::analysis
