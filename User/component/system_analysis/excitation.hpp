#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace mr::component::analysis {
inline constexpr double kTau = 6.28318530717958647692;
enum class Waveform : uint8_t { Step, Sine, LinearSweep };
struct ExcitationConfig {
  Waveform waveform = Waveform::Step;
  float offset = 0;        // 与被测通道相同的物理量，阶跃从 offset 变为 offset + amplitude。
  float amplitude = 0;     // 允许负阶跃或反相正弦。
  float sample_hz = 0;
  uint32_t samples = 0;    // 固定次数，避免依赖浮点时间累加来决定停止。
  float start_hz = 0;
  float end_hz = 0;        // 线性扫频在窗口右边界的频率。
};

// 只产生试验参考值。授权、目标限位、退出后的控制权交还均由项目负责。
class Excitation final {
 public:
  bool Start(const ExcitationConfig& config) {
    Stop();
    if (!std::isfinite(config.offset) || !std::isfinite(config.amplitude) ||
        !std::isfinite(config.offset + config.amplitude) || config.amplitude == 0 ||
        !std::isfinite(config.sample_hz) || config.sample_hz <= 0 || !config.samples) return false;
    if (config.waveform != Waveform::Step) {
      const auto valid = [&](float hz) { return hz > 0 && hz < config.sample_hz * 0.5f; };
      if (!std::isfinite(config.offset - config.amplitude) || !valid(config.start_hz)) return false;
      if (config.waveform == Waveform::LinearSweep) {
        if (!valid(config.end_hz)) return false;
      } else if (config.waveform != Waveform::Sine) return false;
    }
    config_ = config;
    index_ = 0;
    phase_ = 0;
    // 扫频相位为频率的积分，不能直接用 2π f(t) t。
    const double slope = config.waveform == Waveform::LinearSweep
        ? (double(config.end_hz) - config.start_hz) / config.samples : 0;
    increment_ = kTau * (double(config.start_hz) + 0.5 * slope) / config.sample_hz;
    delta_ = kTau * slope / config.sample_hz;
    return true;
  }
  bool Next(float& value) {
    if (!active()) return false;
    float scale = 1;
    if (config_.waveform != Waveform::Step) {
      scale = std::sin(static_cast<float>(phase_));
      phase_ += increment_;
      if (phase_ >= kTau) phase_ -= kTau;
      increment_ += delta_;
    }
    value = config_.offset + config_.amplitude * scale;
    ++index_;
    return true;
  }
  bool active() const { return index_ < config_.samples; }
  void Stop() { index_ = config_.samples; }

 private:
  ExcitationConfig config_{};  // 本次试验参数。
  uint32_t index_ = 0;         // 下一个采样点。
  double phase_ = 0, increment_ = 0, delta_ = 0;  // 有界相位、每点增量和增量的变化量。
};
}  // namespace mr::component::analysis
