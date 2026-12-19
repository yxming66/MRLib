#pragma once
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace mr::component::monitor {
template <class T>
struct Sample {
  uint32_t sequence = 0;      // 每次发布尝试都递增，序号跳变可定位丢样。
  uint32_t timestamp_ms = 0;  // 采样时间，不以通信发送时间覆盖。
  uint32_t dropped = 0;       // 写入该条样本前的累计丢弃数。
  T value{};
};

// 单写单读 FIFO。不能从多个任务/ISR 共同写入；每个数据源独占一个实例。
// 与依赖 CMSIS 屏障的 C 字节环不同，这里只传整条记录，桌面测试也遵守 C++ 内存模型。
template <class T, std::size_t Capacity>
class Channel final {
 public:
  static_assert(std::is_trivially_copyable_v<T> && std::is_copy_assignable_v<T>);
  static_assert(Capacity > 0 && Capacity < UINT32_MAX);
  static_assert(std::atomic<uint32_t>::is_always_lock_free, "requires lock-free indices");
  using Record = Sample<T>;

  // 仅生产者：满时拒绝新样本，绝不改动读者正在读取的槽。
  bool Publish(uint32_t timestamp_ms, const T& value) {
    const auto write = write_.load(std::memory_order_relaxed);
    const auto next = Next(write);
    ++sequence_;
    if (next == read_.load(std::memory_order_acquire)) {
      dropped_.store(dropped() + 1, std::memory_order_relaxed);
      return false;
    }
    slots_[write] = {sequence_, timestamp_ms, dropped(), value};
    write_.store(next, std::memory_order_release);
    return true;
  }
  bool Pop(Record& out) {
    const auto read = read_.load(std::memory_order_relaxed);
    if (read == write_.load(std::memory_order_acquire)) return false;
    out = slots_[read];
    read_.store(Next(read), std::memory_order_release);
    return true;
  }
  // 仅消费者：取调用时队列中最新的一项，丢弃之前的积压。无新记录则不修改 out。
  bool ReadLatest(Record& out) {
    const auto write = write_.load(std::memory_order_acquire);
    if (read_.load(std::memory_order_relaxed) == write) return false;
    out = slots_[write ? write - 1 : Capacity];
    read_.store(write, std::memory_order_release);
    return true;
  }
  uint32_t dropped() const { return dropped_.load(std::memory_order_relaxed); }

 private:
  static uint32_t Next(uint32_t i) { return i == Capacity ? 0 : i + 1; }
  std::array<Record, Capacity + 1> slots_{};  // 预留一个槽区分空和满。
  std::atomic<uint32_t> write_{0}, read_{0}, dropped_{0};
  uint32_t sequence_ = 0;                    // 只由生产者更新。
};
}  // namespace mr::component::monitor
