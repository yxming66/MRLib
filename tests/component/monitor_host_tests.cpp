#include <cassert>
#include <thread>
#include "component/monitor/channel.hpp"

int main() {
  using mr::component::monitor::Channel;
  Channel<int, 2> samples;
  Channel<int, 2>::Record r{};
  assert(!samples.ReadLatest(r));
  assert(samples.Publish(UINT32_MAX, 1) && samples.Publish(0, 2));
  assert(!samples.Publish(1, 3) && samples.dropped() == 1);
  assert(samples.Pop(r) && r.timestamp_ms == UINT32_MAX && r.value == 1);
  assert(samples.Publish(2, 4));
  assert(samples.ReadLatest(r) && r.sequence == 4 && r.dropped == 1 && r.value == 4);
  assert(!samples.Pop(r) && r.sequence == 4);
  // 两个真实线程反复复用槽，检查发布顺序和样本完整性。
  struct Pair { uint32_t value, inverse; };
  Channel<Pair, 7> queue;
  constexpr uint32_t count = 50000;
  std::thread writer([&] {
    for (uint32_t i = 0; i < count; ++i)
      while (!queue.Publish(i, {i, ~i})) std::this_thread::yield();
  });
  Channel<Pair, 7>::Record record;
  for (uint32_t i = 0; i < count; ++i) {
    while (!queue.Pop(record)) std::this_thread::yield();
    assert(record.timestamp_ms == i && record.value.value == i && record.value.inverse == ~i);
    assert(record.sequence == i + 1 + record.dropped);
  }
  writer.join();
}
