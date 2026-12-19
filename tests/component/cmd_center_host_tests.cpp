#include "component/cmd_center/cmd_center.hpp"
#include <cassert>

namespace {
struct Sample {
  explicit Sample(uint32_t* t) : time(t) {}
  uint32_t timestamp_ms() const { return *time; }
  uint32_t* time;
};
struct Other : Sample { using Sample::Sample; };
struct Build { void operator()(int& out) const { out = 6; } };
struct Hold { void operator()(int& out) const { out = 3; } };
struct Safe { void operator()(int& out) const { out = 0; } };
}
int main() {
  using namespace cmd;
  uint32_t t = UINT32_MAX - 3, t2 = 3;
  int first = -1, second = -1;
  bool stopped = false, conflict = false;
  Center<2, 2, 8> center;
  center.input<Sample>("remote", &t).input<Other>("vision", &t2);
  center.global().safety([&] { return stopped; });
  center.output<int>("a", [&](int n) { first = n; return true; })
      .hold<Hold>().safe<Safe>().arbitrate(HighestPriority{TieBreak::RejectConflict})
      .routes(from<Sample, Other, Build>().id(13).priority(Priority::Auto),
              from<Other, Build>().when([&] { return conflict; }).priority(Priority::Auto));
  center.output<int>("b", [&](int n) { second = n; return false; })
      .arbitrate(HighestPriority{TieBreak::Freshest})
      .route(from<Other, Build>().priority(Priority::Auto));
  const auto& a = *center.output_status(0);
  const auto& b = *center.output_status(1);
  assert(!center.output_status(2) && a.decision == Decision::NotRun);
  center.tick(6);
  assert(!a.published && a.timestamp_valid && a.source_received_ms == t && a.generated_ms == 6);
  center.publish();
  assert(first == 6 && second == 6 && a.route_id == 13 && b.route_id == 1);
  assert(a.publish_ok && b.published && !b.publish_ok && !center.last_publish_ok());
  conflict = true;
  center.tick(7).publish();
  assert(first == 3 && a.decision == Decision::Hold && a.reason == Reason::Conflict && !a.route_id);
  stopped = true;
  center.tick(8).publish();
  assert(first == 0 && a.decision == Decision::Safe && a.reason == Reason::GlobalStop);
  assert(!a.timestamp_valid && b.decision == Decision::Default && second == 0);
  stopped = false;
  t2 = 100;
  center.tick(9).publish();
  assert(b.reason == Reason::NoCandidate && !b.route_id);
  Center<1,1,3> invalid;
  invalid.input<Sample>("x", &t);
  invalid.output<int>("y", [&](int n) { first = n; }).safe<Safe>()
      .routes(from<Sample, Build>().id(11), from<Sample, Build>().id(11));
  invalid.tick(10).publish();
  assert(invalid.overflowed() && invalid.output_status(0)->reason == Reason::ConfigurationError);
}
