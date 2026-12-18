#include <cassert>
#include <cmath>
#include <limits>

#include "component/filter/ekf.hpp"
#include "component/filter/kf.hpp"
#include "component/math/matrix.hpp"
#include "component/trajectory/cubic_blend.hpp"
#include "component/trajectory/online_trapezoid.hpp"
#include "component/trajectory/quintic_blend.hpp"
#include "component/trajectory/s_curve.hpp"
#include "component/trajectory/trapezoid.hpp"

namespace m = mr::component::math;
namespace mm = m::matrix;
using M = m::Matrix<2, 2>;

static void Solver() {
  const float values[] = {0, 2, 1, 3};
  M a(values), b = mm::identity<2>(), x;
  assert(mm::solve(a, b, &x));
  assert((a * x - b).norm() < 1e-5f);
  assert(mm::inverse(a, &a));  // coefficient/output alias
  assert((a - x).norm() < 1e-5f);
  a = M(values);
  assert(mm::solve(a, b, &b));  // RHS/output alias
  assert((b - x).norm() < 1e-5f);
  assert(!mm::solve(a, b, &x, -1));
  assert(x.norm() == 0);
  b[0][0] = std::numeric_limits<float>::infinity();
  assert(!mm::solve(a, b, &x));
  assert(x.norm() == 0);
  const float singular[] = {1, 2, 2, 4};
  assert(!mm::inverse(M(singular), &x));
  assert(x.norm() == 0);
  assert(!mm::inverse(a, &x, std::numeric_limits<float>::quiet_NaN()));
  const float tiny[] = {1e-20f, 0, 0, 1e-20f};
  b = mm::ones<2, 2>() * 1e30f;
  assert(!mm::solve(M(tiny), b, &x, 1e-30f));
  assert(x.norm() == 0);
}

using E = mr::comp::filter::ekf<1, 1>;
static bool Transition(const E::State& x, const E::Control&, E::State* out, void*) {
  (*out)[0][0] = x[0][0] * 2;
  return true;
}
static bool Jacobian(const E::State&, const E::Control&, E::StateTransition* out, void*) {
  (*out)[0][0] = 2;
  return true;
}
static bool Observation(const E::State& x, E::Measurement* out, void*) {
  *out = x;
  return true;
}
static bool ObservationJacobian(const E::State&, E::Observation* out, void*) {
  (*out)[0][0] = 1;
  return true;
}

template <class Filter>
static void Rollback(Filter filter) {
  const auto x = filter.state();
  const auto p = filter.covariance();
  typename Filter::Measurement bad;
  bad[0][0] = std::numeric_limits<float>::quiet_NaN();
  assert(!filter.Step(bad));
  assert(!filter.valid());
  assert((filter.state() - x).norm() == 0);
  assert((filter.covariance() - p).norm() == 0);
  assert(filter.innovation().norm() == 0);
  filter.Reset();
  assert(filter.valid());
  typename Filter::Measurement good;
  good[0][0] = 3;
  assert(filter.Step(good));
  assert(filter.state()[0][0] > x[0][0]);
}

namespace tr = mr::comp::traj;
static void Trajectories() {
  for (float distance : {0.001f, 0.2f, 3.0f, 20.0f, -3.0f}) {
    tr::SCurveProfile p;
    assert(p.Configure({distance, 2, 3, 10}));
    const float dt = p.Duration() / 5000;
    auto prev = p.Sample(0);
    for (int k = 1; k <= 5000; ++k) {
      const auto now = p.Sample(k * dt);
      assert(now.valid);
      assert(std::fabs(now.velocity) <= 2.00001f);
      assert(std::fabs(now.acceleration) <= 3.00001f);
      assert(std::fabs(now.acceleration - prev.acceleration) <= 10.01f * dt + 1e-6f);
      const float avg_v = (now.velocity + prev.velocity) / 2;
      assert(std::fabs((now.position - prev.position) / dt - avg_v) < 0.01f);
      prev = now;
    }
    auto end = p.Sample(p.Duration());
    assert(end.finished && end.position == distance && end.velocity == 0 && end.acceleration == 0);
    assert(!p.Sample(NAN).valid);
  }
  tr::SynchronizedProfile<2, tr::SCurveProfile> sync;
  assert(sync.Configure({{{1, 2, 3, 10}, {8, 2, 3, 10}}}));
  const float t = sync.Duration();
  assert(!sync.SampleAxis(0, t * 0.99f).finished);
  assert(!sync.SampleAxis(1, t * 0.99f).finished);
  assert(sync.SampleAxis(0, t).position == 1 && sync.SampleAxis(1, t).position == 8);
  assert(!sync.Configure({{{1, 2, 3, 10}, {NAN, 2, 3, 10}}}));
  assert(!sync.SampleAxis(0, 0).valid && sync.Axis(0) == nullptr);
  tr::TrapezoidProfile p;
  assert(p.ConfigureForDuration({1, 2, 3},
                                10000));  // cancellation used to drop the acceleration phase
  auto mid = p.Sample(5000);
  assert(mid.valid && std::fabs(mid.position - 0.5f) < 1e-5f && mid.velocity > 0);
  assert(p.Sample(10000).position == 1);
  assert(!p.Sample(NAN).valid);
  assert(!p.Configure({1, -1, 2}));
  float velocity = 1, position = 0;
  for (int k = 0; k < 20000; ++k) {
    const float target = k < 2 ? 0.0001f : -1.0f;
    const float old = velocity;
    auto out = tr::update_trapezoid_axis(position, target, &velocity, 2, 3, 0.001f);
    assert(out.valid && std::fabs(velocity - old) <= 0.003001f);
    position = out.position;
  }
  assert(std::fabs(position + 1) <= 0.002f && velocity == 0);
  const float old = velocity;
  assert(!tr::update_trapezoid_axis(position, 2, &velocity, 2, 3, NAN).valid);
  assert(velocity == old);
  assert(!tr::sample_cubic_blend(NAN, 1).valid);
  assert(tr::cubic_blend_duration_from_limits(1, 1, 1, NAN) < 0);

  // 用已知多项式及其解析导数校验，q(t) = 1 - t + t² + t⁵，T = 2 秒。
  tr::QuinticBernstein curve;
  assert(!curve.Sample(0).valid);
  assert(curve.Configure({1, -1, 2}, {35, 83, 162}, 2));
  for (int i = 0; i <= 100; ++i) {
    const double t = i / 50.0;
    const auto x = curve.Sample(t);
    assert(x.valid && x.finished == (i == 100));
    assert(std::fabs(x.position - (1 - t + t*t + std::pow(t, 5))) < 1e-11);
    assert(std::fabs(x.velocity - (-1 + 2*t + 5*std::pow(t, 4))) < 1e-11);
    assert(std::fabs(x.acceleration - (2 + 20*t*t*t)) < 1e-11);
  }
  assert(!curve.Configure({}, {}, 0) && !curve.Configure({}, {0, NAN, 0}, 1));
  assert(curve.Sample(3).velocity == 83 && curve.Sample(-1).velocity == -1);
  assert(!curve.Sample(NAN).valid && curve.WithinLimits(83, 162));
  assert(curve.Configure({0, 1, 0}, {0, -1, 0}, 1));
  assert(!curve.WithinPosition(-0.1, 0.1) && !curve.WithinLimits(2, 1));

  for (const double distance : {-2.0, 0.1, 10.0}) {
    const double duration = tr::quintic_blend_duration_from_limits(distance, 2.0, 3.0);
    assert(duration > 0.0);
    const auto start = tr::sample_quintic_blend(0.0, duration);
    const auto end = tr::sample_quintic_blend(duration, duration);
    assert(start.valid && !start.finished && start.s == 0 && start.ds == 0 && start.dds == 0);
    assert(end.valid && end.finished && end.s == 1 && end.ds == 0 && end.dds == 0);
    double progress = start.s;
    for (int k = 1; k < 1000; ++k) {
      const auto sample = tr::sample_quintic_blend(duration * k / 1000.0, duration);
      assert(sample.valid && sample.s >= progress && sample.s < 1.0);
      assert(std::fabs(distance * sample.ds) <= 2.0 + 1e-10);
      assert(std::fabs(distance * sample.dds) <= 3.0 + 1e-10);
      progress = sample.s;
    }
  }
  assert(tr::quintic_blend_duration_from_limits(0, 1, 1) == 0);
  assert(tr::sample_quintic_blend(0, 0).finished);
  assert(tr::quintic_blend_duration_from_limits(1, 0, 1) < 0);
  assert(!tr::sample_quintic_blend(NAN, 1).valid);
  assert(!tr::sample_quintic_blend(1, -1).valid);
}

int main() {
  Solver();
  Trajectories();
  mr::comp::filter::kf<1, 1>::Config c;
  c.A[0][0] = 2;
  c.x0[0][0] = 1;
  Rollback(mr::comp::filter::kf<1, 1>(c));
  E::Config e;
  e.transition = Transition;
  e.transition_jacobian = Jacobian;
  e.observation = Observation;
  e.observation_jacobian = ObservationJacobian;
  e.x0[0][0] = 1;
  Rollback(E(e));
  c.P0[0][0] = -1;
  assert((!mr::comp::filter::kf<1, 1>(c).valid()));
  const float indefinite[] = {1, 2, 2, 1};
  assert(!mm::is_covariance(M(indefinite)));
  const float singular[] = {1, 1, 1, 1};
  assert(mm::is_covariance(M(singular)));
}
