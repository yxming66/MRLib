#include <cassert>
#include <cmath>
#include "component/system_analysis/sine_response.hpp"
#include "component/system_analysis/step_response.hpp"

using namespace mr::component::analysis;
int main() {
  Excitation signal;
  float value = 0;
  assert(!signal.Next(value));
  assert(signal.Start({Waveform::Step, 3, -2, 100, 2}));
  assert(signal.Next(value) && value == 1 && signal.Next(value) && !signal.Next(value));
  assert(!signal.Start({Waveform::Sine, 0, 1, 100, 10, 50}));
  assert(signal.Start({Waveform::LinearSweep, 0, 1, 1000, 500, 10, 60}));
  for (int i = 0; i < 500; ++i) {
    const double t = i * 0.001;
    assert(signal.Next(value));
    assert(std::fabs(value - std::sin(kTau * (10*t + 50*t*t))) < 1e-5);
  }
  assert(!signal.active());
  assert(signal.Start({Waveform::Sine, 1, 2, 100, 100, 5}));
  signal.Stop();
  assert(!signal.Next(value));

  StepResponse step;
  assert(!step.Start(0, 0, 100));
  assert(step.Start(10, 0, 100, 0.02f, 3));
  for (float y : {10.f, 8.f, 4.f, 0.5f, -1.f, 0.1f, 0.f, -0.1f}) assert(step.Add(y));
  const auto& r = step.metrics();
  assert(r.rose && r.settled && std::fabs(r.rise_time_s - 0.02) < 1e-7);
  assert(std::fabs(r.overshoot_percent - 10) < 1e-6 && r.peak == -1);
  assert(std::fabs(r.settling_time_s - 0.05) < 1e-7 && std::fabs(r.steady_error) < 1e-6);
  assert(step.Add(1) && !r.settled && !step.Add(NAN) && r.samples == 9);
  assert(step.Start(0, 2, 100) && !step.metrics().rose);

  SineResponse fit;
  SineMetrics m;
  assert(!fit.Start(100, 51) && !fit.Measure(m));
  assert(fit.Start(1000, 17));
  for (int i = 0; i < 861; ++i) {
    const double a = kTau * 17 * i / 1000 - 2.9;
    assert(fit.Add(4 + 3*std::sin(a), -2 + 1.5*std::sin(a - 0.8) + 0.01*std::sin(i)));
    if (i == 20) assert(!fit.Measure(m));
  }
  assert(fit.Measure(m) && std::fabs(m.gain - 0.5) < 0.0001);
  assert(std::fabs(m.phase_rad + 0.8) < 0.0001 && !fit.Add(1, INFINITY));
  assert(fit.Start(100, 5));
  for (int i = 0; i < 200; ++i) assert(fit.Add(1, std::sin(i)));
  assert(!fit.Measure(m));
}
