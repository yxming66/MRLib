#pragma once
#include "protocol.hpp"
#include "component/controller/pid.hpp"

namespace bench {
using mr::component::parameter::Range;
using mr::component::parameter::Result;
inline constexpr Settings kDefaults{1, 0, 0, 1000};  // 集成时可以从 robot_config.hpp 传入。

// 可在主机和 STM32 上复用。通信只传值，不能从收包回调直接修改控制器。
class Bench final {
 public:
  bool Init(Settings defaults = kDefaults) {
    return parameters_.Init(defaults, Validate, 100) && Configure(defaults);
  }
  // 控制任务：只在调试授权、执行器撤权时开启写入。真实项目自行实现无扰切换。
  bool Step(uint32_t now_ms, bool allow_tuning, float target, float feedback, float& output) {
    parameters_.ApplyPending(now_ms, allow_tuning,
        [this](const Settings& s) { return Configure(s); });
    const auto step = controller_.Step(target, feedback, parameters_.active().period_us * 1e-6f);
    if (!step.valid) return false;
    output = step.output;
    (void)samples_.Publish(now_ms, {target, feedback, output, parameters_.version()});
    return true;
  }
  // 通信任务：初始化后绑定一次，Dispatch 时记录本板接收时间。
  template <uint8_t N>
  bool Bind(mr::link::BasicInstance<N>& link, uint32_t (*clock_ms)()) {
    if (!clock_ms) return false;
    clock_ = clock_ms;
    return link.template On<Request>([](const Request& request, void* ctx) {
      auto& self = *static_cast<Bench*>(ctx);
      if (self.sending_ || !self.parameters_.Submit(request, self.clock_())) ++self.busy_;
    }, this) == MRLINK_OK;
  }
  // 每次至多发送一帧，回执优先。传输繁忙时保留回执；普通监控数据允许丢弃。
  template <uint8_t N>
  bool Service(mr::link::BasicInstance<N>& link) {
    if (!sending_) sending_ = parameters_.TakeReply(reply_);
    if (sending_) {
      if (!link.Publish(reply_)) return false;
      sending_ = false;
      return true;
    }
    Record record;
    return !samples_.ReadLatest(record) || link.Publish(record);
  }
  uint32_t busy() const { return busy_; }  // 仅通信任务读取。协议约定一次只发一条请求。

 private:
  static Result Validate(const Settings& current, const Settings& next) {
    if (next.period_us != current.period_us) return Result::ReadOnly;
    if (!Range<uint32_t>{100, 10000}.Contains(next.period_us) ||
        !Range<float>{0, 10}.Contains(next.kp) || !Range<float>{0, 5}.Contains(next.ki) ||
        !Range<float>{0, 1}.Contains(next.kd)) return Result::Invalid;
    return Result::Applied;
  }
  bool Configure(const Settings& s) {
    mr::comp::cntlr::pid_config config;
    config.gains = {1, s.kp, s.ki, s.kd};
    config.control_freq_hz = 1e6f / static_cast<float>(s.period_us);
    config.output_limit = mr::comp::cntlr::SymmetricLimit::Abs(5);
    mr::comp::cntlr::pid candidate(config);
    if (!candidate.ready()) return false;
    controller_ = candidate;
    return true;
  }
  Parameters parameters_{};             // 通信与控制之间的单次事务。
  Samples samples_{};                   // 控制写、通信读。
  mr::comp::cntlr::pid controller_{};    // 控制任务独占。
  uint32_t (*clock_)() = nullptr;        // 下列成员仅在通信任务使用。
  Reply reply_{};
  bool sending_ = false;
  uint32_t busy_ = 0;
};
}  // namespace bench
