#pragma once

#include <array>
#include <cmath>

namespace mr::comp::traj {

struct QuinticState {
  double position = 0.0;
  double velocity = 0.0;
  double acceleration = 0.0;
};

struct QuinticSample : QuinticState {
  bool finished = false;
  bool valid = false;
};

/*
五次伯恩斯坦曲线的推导

1. 设段时长 T > 0，实际时间 t ∈ [0,T]，归一化时间 u = t/T。
   B_i^n(u) = C(n,i) u^i (1-u)^(n-i)，C(n,i) = n! / (i!(n-i)!)。
   五次基函数的二项式系数依次为 1、5、10、10、5、1。
   q(t) = Σ(i=0..5) P_i B_i^5(u)
        = P0(1-u)^5 + 5P1 u(1-u)^4 + 10P2 u²(1-u)^3
          + 10P3 u³(1-u)² + 5P4 u⁴(1-u) + P5 u⁵。

2. 对基函数用乘积法则，利用 i C(n,i) = n C(n-1,i-1) 和
   (n-i) C(n,i) = n C(n-1,i)，可得（越界的基函数取零）
   dB_i^n/du = n (B_{i-1}^{n-1} - B_i^{n-1})。
   将第一项求和下标平移一位，合并同次基函数，得到相邻控制点之差。
   又因 du/dt = 1/T，每对实际时间求导一次都要再除以 T。
   v(t) = Σ(i=0..4) V_i B_i^4(u)，V_i = 5(P_{i+1}-P_i)/T。
   a(t) = Σ(i=0..3) A_i B_i^3(u)，A_i = 4(V_{i+1}-V_i)/T
                                         = 20(P_{i+2}-2P_{i+1}+P_i)/T²。

3. u=0 时只有首个基函数为 1，u=1 时只有末个为 1，其余均为 0。
   起点 (q0,v0,a0) = (P0,V0,A0)，终点 (q1,v1,a1) = (P5,V4,A3)。
   先由位置确定 P0、P5，再由速度反解 P1、P4，最后由加速度反解 P2、P3。
   P0 = q0                         P5 = q1
   P1 = q0 + v0 T/5                P4 = q1 - v1 T/5
   P2 = q0 + 2v0 T/5 + a0 T²/20    P3 = q1 - 2v1 T/5 + a1 T²/20

   终点静止时 v1=a1=0，故 P3=P4=P5=q1。若起点也静止，则 P0=P1=P2=q0。
*/
class QuinticBernstein {
 public:
  // 每段配置一次。配置失败时保留上一条曲线。
  bool Configure(QuinticState start, QuinticState end, double duration_s) {
    const double t = duration_s;
    if (!std::isfinite(t) || t <= 0.0) return false;
    const double d0 = start.velocity * (t / 5), d1 = end.velocity * (t / 5);
    const double b0 = start.acceleration * (t / 4), b1 = end.acceleration * (t / 4);
    const std::array<double, 6> p{
        start.position, start.position + d0, start.position + 2 * d0 + b0 * (t / 5),
        end.position - 2 * d1 + b1 * (t / 5), end.position - d1, end.position};
    // 直接代入两端导数，避免相近的大数相减。middle 对应 V2 = 5(P3-P2)/T。
    const double middle = (end.position - start.position) / t * 5 -
                          2 * (start.velocity + end.velocity) + b1 - b0;
    const std::array<double, 5> v{start.velocity, start.velocity + b0, middle,
                                  end.velocity - b1, end.velocity};
    const std::array<double, 4> a{start.acceleration, (v[2] - v[1]) / t * 4,
                                  (v[3] - v[2]) / t * 4, end.acceleration};
    for (double x : p) if (!std::isfinite(x)) return false;
    for (double x : v) if (!std::isfinite(x)) return false;
    for (double x : a) if (!std::isfinite(x)) return false;
    position_ = p;
    velocity_ = v;
    acceleration_ = a;
    duration_ = t;
    return true;
  }

  // 时间超出区间时返回对应端点状态，结束后仍保留指定的终点速度和加速度。
  QuinticSample Sample(double elapsed_s) const {
    if (duration_ <= 0 || !std::isfinite(elapsed_s)) return {};
    const bool finished = elapsed_s >= duration_;
    const double u = finished ? 1.0 : (elapsed_s <= 0 ? 0.0 : elapsed_s / duration_);
    const QuinticState state{Evaluate(position_, u), Evaluate(velocity_, u),
                             Evaluate(acceleration_, u)};
    if (!std::isfinite(state.position) || !std::isfinite(state.velocity) ||
        !std::isfinite(state.acceleration)) return {};
    return {state, finished, true};
  }

  // 利用凸包性质保守检查整段曲线，覆盖区间内部的极值。
  bool WithinPosition(double lo, double hi) const {
    return duration_ > 0 && std::isfinite(lo) && std::isfinite(hi) && lo <= hi &&
           Within(position_, lo, hi);
  }
  bool WithinLimits(double max_velocity, double max_acceleration) const {
    return duration_ > 0 && std::isfinite(max_velocity) && max_velocity > 0 &&
           std::isfinite(max_acceleration) && max_acceleration > 0 &&
           Within(velocity_, -max_velocity, max_velocity) &&
           Within(acceleration_, -max_acceleration, max_acceleration);
  }

 private:
  template <std::size_t N>
  static double Evaluate(std::array<double, N> p, double t) {
    const double u = 1.0 - t;
    for (std::size_t n = N - 1; n > 0; --n)
      for (std::size_t i = 0; i < n; ++i) p[i] = u * p[i] + t * p[i + 1];
    return p[0];
  }

  // 若控制点超界，沿中点细分曲线再判断。达到深度上限仍无法确认时返回失败。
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
      for (std::size_t i = 0; i < n; ++i) p[i] = 0.5 * p[i] + 0.5 * p[i + 1];
      left[N - n] = p[0];
      right[n - 1] = p[n - 1];
    }
    return Within(left, lo, hi, depth - 1) && Within(right, lo, hi, depth - 1);
  }

  std::array<double, 6> position_{};
  std::array<double, 5> velocity_{};
  std::array<double, 4> acceleration_{};
  double duration_ = 0.0;
};

struct QuinticBlendSample {
  double s = 0.0;    // 归一化进度，范围 [0, 1]。
  double ds = 0.0;   // 进度对时间的一阶导数，单位 1/s。
  double dds = 0.0;  // 进度对时间的二阶导数，单位 1/s²。
  bool finished = false;
  bool valid = false;
};

// 两端静止的归一化进度接口，零时长表示立即完成。
inline QuinticBlendSample sample_quintic_blend(double elapsed, double duration) {
  if (!std::isfinite(elapsed)) return {};
  if (duration == 0.0) return {elapsed >= 0 ? 1.0 : 0.0, 0, 0, elapsed >= 0, true};
  QuinticBernstein curve;
  if (!curve.Configure({0, 0, 0}, {1, 0, 0}, duration)) return {};
  const auto x = curve.Sample(elapsed);
  return {x.position, x.velocity, x.acceleration, x.finished, x.valid};
}

// 仅当两端速度、加速度均为零时，归一化进度 s(u) = 10u³ - 15u⁴ + 6u⁵。
// ds/du = 30u²(1-u)²，峰值 15/8。d²s/du² = 60u(1-u)(1-2u)，绝对峰值 10/√3。
// 位移为 D 时，最短时长 T = max(15|D|/(8 vmax), √(10|D|/(√3 amax)))。
// 多轴同步时取各轴时长的最大值。参数无效或时长溢出时返回 -1。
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

}
