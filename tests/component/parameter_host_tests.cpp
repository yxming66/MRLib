#include <cassert>
#include "component/parameter/transaction.hpp"

using namespace mr::component::parameter;
int main() {
  struct Limits { float low, high; bool enabled; };
  using Params = Transaction<Limits>;
  Params p;
  const auto check = [](const Limits& current, const Limits& next) {
    if (current.enabled != next.enabled) return Result::ReadOnly;
    const Range<float> range{-1, 1};
    return range.Contains(next.low) && range.Contains(next.high) && next.low < next.high
        ? Result::Applied : Result::Invalid;
  };
  assert(!p.Init({NAN, 1, true}, check, 20));
  assert(p.Init({-1, 1, true}, check, 20));
  unsigned calls = 0;
  bool accept = true;
  auto apply = [&](const Limits&) { ++calls; return accept; };
  Params::Reply reply;
  auto run = [&](Params::Request req, Result expected, bool allowed = true, uint32_t now = 5) {
    assert(p.Submit(req, UINT32_MAX - 5));
    assert(!p.Submit(req, now) && !p.TakeReply(reply));
    assert(p.ApplyPending(now, allowed, apply) && !p.ApplyPending(now, allowed, apply));
    assert(!p.Submit(req, now) && p.TakeReply(reply));
    assert(reply.id == req.id && reply.result == expected && reply.version == p.version());
  };
  const Params::Request change{42, 0, Operation::Replace, {-0.4f, 0.5f, true}};
  run(change, Result::NotAllowed, false);
  run(change, Result::Expired, true, 15);
  run({43, 0, Operation::Replace, {-0.2f, 1, false}}, Result::ReadOnly);
  run({44, 0, Operation::Replace, {0.1f, NAN, true}}, Result::Invalid);
  run({45, 0, Operation::Replace, {0.5f, 0.2f, true}}, Result::Invalid);
  assert(!calls && p.active().low == -1);
  accept = false;
  run(change, Result::ApplyFailed);
  assert(p.version() == 0 && p.active().high == 1);
  accept = true;
  run(change, Result::Applied, true, 14);
  run(change, Result::VersionConflict);
  run({46, 0, Operation::Read, {}}, Result::Current, false);
  assert(reply.value.low == -0.4f && reply.value.high == 0.5f && reply.version == 1);
  run({47, 1, Operation::RestoreDefaults, {}}, Result::Applied);
  assert(calls == 3 && p.active().low == -1 && p.version() == 2);
}
