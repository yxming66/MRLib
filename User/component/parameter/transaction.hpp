#pragma once
#include <atomic>
#include <cmath>
#include <cstdint>
#include <type_traits>

namespace mr::component::parameter {
enum class Operation : uint8_t { Read, Replace, RestoreDefaults };
enum class Result : uint8_t {
  Current, Applied, Invalid, ReadOnly, VersionConflict, NotAllowed, ApplyFailed, Expired
};

template <class T>
struct Range {
  static_assert(std::is_arithmetic_v<T>);
  T minimum, maximum;
  bool Contains(T value) const {
    if constexpr (std::is_floating_point_v<T>) {
      if (!std::isfinite(value) || !std::isfinite(minimum) || !std::isfinite(maximum)) return false;
    }
    return value >= minimum && value <= maximum;
  }
};

// 一次修改一整份项目配置。通信侧 Submit -> TakeReply，控制侧在周期边界 ApplyPending。
// 单个在途请求，回执未取走时拒绝覆盖；禁止多个通信线程并发调用。
template <class Config>
class Transaction final {
 public:
  static_assert(std::is_trivially_copyable_v<Config> && std::is_copy_assignable_v<Config>);
  static_assert(std::atomic<uint32_t>::is_always_lock_free);
  struct Request {
    uint32_t id = 0;
    uint32_t expected_version = 0;
    Operation operation = Operation::Read;
    Config value{};
  };
  struct Reply {
    uint32_t id = 0, version = 0;
    Result result = Result::Current;
    Config value{};  // 拒绝时也返回实际生效的快照。
  };
  // 校验器返回 Applied 表示同意；由项目定义只读字段、单位、范围和跨字段约束。
  using Validate = Result (*)(const Config& current, const Config& proposed);
  bool Init(const Config& defaults, Validate validate, uint32_t max_age_ms) {
    if (validate_ || !validate || !max_age_ms || max_age_ms > INT32_MAX ||
        validate(defaults, defaults) != Result::Applied) return false;
    defaults_ = active_ = defaults;
    max_age_ms_ = max_age_ms;
    validate_ = validate;
    return true;
  }
  // received_ms 来自本板接收时钟，不使用 PC 的时钟。
  bool Submit(const Request& request, uint32_t received_ms) {
    if (!validate_ || state_.load(std::memory_order_acquire) != Idle) return false;
    request_ = request;
    received_ms_ = received_ms;
    state_.store(Pending, std::memory_order_release);
    return true;
  }
  bool TakeReply(Reply& reply) {
    if (state_.load(std::memory_order_acquire) != Replied) return false;
    reply = reply_;
    state_.store(Idle, std::memory_order_release);
    return true;
  }
  // 仅控制任务：回调应先构造临时控制器，成功后再整体替换；失败不得改动原对象。
  // 返回 true 代表处理了请求，成功与否以 Reply.result 为准。
  template <class Apply>
  bool ApplyPending(uint32_t now_ms, bool allow_write, Apply apply) {
    if (state_.load(std::memory_order_acquire) != Pending) return false;
    const auto result = Process(now_ms, allow_write, apply);
    reply_ = {request_.id, version_, result, active_};
    state_.store(Replied, std::memory_order_release);
    return true;
  }
  const Config& active() const { return active_; }  // 仅控制任务；通信侧用 Read。
  uint32_t version() const { return version_; }

 private:
  template <class Apply>
  Result Process(uint32_t now_ms, bool allow_write, Apply& apply) {
    if (request_.operation == Operation::Read) return Result::Current;
    if (request_.operation != Operation::Replace && request_.operation != Operation::RestoreDefaults)
      return Result::Invalid;
    if (!allow_write) return Result::NotAllowed;
    if (now_ms - received_ms_ > max_age_ms_) return Result::Expired;
    if (request_.expected_version != version_) return Result::VersionConflict;
    const auto& next = request_.operation == Operation::RestoreDefaults ? defaults_ : request_.value;
    const auto check = validate_(active_, next);
    if (check != Result::Applied) return check;
    if (!apply(next)) return Result::ApplyFailed;
    active_ = next;
    ++version_;
    return Result::Applied;
  }
  enum : uint32_t { Idle, Pending, Replied };
  std::atomic<uint32_t> state_{Idle};  // 发布请求和回执时转交普通数据的读写权。
  Config defaults_{}, active_{};
  Validate validate_ = nullptr;
  uint32_t version_ = 0, max_age_ms_ = 0, received_ms_ = 0;
  Request request_{};
  Reply reply_{};
};
}  // namespace mr::component::parameter
