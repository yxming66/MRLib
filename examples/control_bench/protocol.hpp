#pragma once
#include "component/communication/mrlink/mrlink.hpp"
#include "component/monitor/channel.hpp"
#include "component/parameter/transaction.hpp"

namespace bench {
struct Settings {
  float kp, ki, kd;
  uint32_t period_us;  // 配置回读包含控制周期，线上不可改。
};
using Parameters = mr::component::parameter::Transaction<Settings>;
using Request = Parameters::Request;
using Reply = Parameters::Reply;
struct Reading {
  float target, feedback, output;
  uint32_t parameter_version;
};
using Samples = mr::component::monitor::Channel<Reading, 16>;
using Record = Samples::Record;
}  // namespace bench

// 项目专属主题和显式小端编解码，调试组件本身不依赖 MRLink。
MRLINK_TOPIC(bench::Request, 0x70)
MRLINK_TOPIC(bench::Reply, 0x71)
MRLINK_TOPIC(bench::Record, 0x72)
namespace mr::link {
namespace bench_wire {
inline void Put(uint8_t* p, const bench::Settings& s) {
  wire::PutF32(p, s.kp);
  wire::PutF32(p + 4, s.ki);
  wire::PutF32(p + 8, s.kd);
  wire::PutU32(p + 12, s.period_us);
}
inline bench::Settings Get(const uint8_t* p) {
  return {wire::GetF32(p), wire::GetF32(p + 4), wire::GetF32(p + 8), wire::GetU32(p + 12)};
}
}  // namespace bench_wire

template <> struct MessageCodec<bench::Request> {
  static constexpr uint16_t size = 25;
  static bool Encode(const bench::Request& v, uint8_t* p, uint16_t n) {
    if (!p || n != size) return false;
    wire::PutU32(p, v.id);
    wire::PutU32(p + 4, v.expected_version);
    p[8] = static_cast<uint8_t>(v.operation);
    bench_wire::Put(p + 9, v.value);
    return true;
  }
  static bool Decode(const uint8_t* p, uint16_t n, bench::Request* v) {
    if (!p || !v || n != size) return false;
    *v = {wire::GetU32(p), wire::GetU32(p + 4),
          static_cast<component::parameter::Operation>(p[8]), bench_wire::Get(p + 9)};
    return true;
  }
};
template <> struct MessageCodec<bench::Reply> {
  static constexpr uint16_t size = 25;
  static bool Encode(const bench::Reply& v, uint8_t* p, uint16_t n) {
    if (!p || n != size) return false;
    wire::PutU32(p, v.id);
    wire::PutU32(p + 4, v.version);
    p[8] = static_cast<uint8_t>(v.result);
    bench_wire::Put(p + 9, v.value);
    return true;
  }
  static bool Decode(const uint8_t* p, uint16_t n, bench::Reply* v) {
    if (!p || !v || n != size || p[8] > static_cast<uint8_t>(component::parameter::Result::Expired))
      return false;
    *v = {wire::GetU32(p), wire::GetU32(p + 4),
          static_cast<component::parameter::Result>(p[8]), bench_wire::Get(p + 9)};
    return true;
  }
};
template <> struct MessageCodec<bench::Record> {
  static constexpr uint16_t size = 28;
  static bool Encode(const bench::Record& r, uint8_t* p, uint16_t n) {
    if (!p || n != size) return false;
    wire::PutU32(p, r.sequence);
    wire::PutU32(p + 4, r.timestamp_ms);
    wire::PutU32(p + 8, r.dropped);
    wire::PutF32(p + 12, r.value.target);
    wire::PutF32(p + 16, r.value.feedback);
    wire::PutF32(p + 20, r.value.output);
    wire::PutU32(p + 24, r.value.parameter_version);
    return true;
  }
  static bool Decode(const uint8_t* p, uint16_t n, bench::Record* r) {
    if (!p || !r || n != size) return false;
    *r = {wire::GetU32(p), wire::GetU32(p + 4), wire::GetU32(p + 8),
          {wire::GetF32(p + 12), wire::GetF32(p + 16), wire::GetF32(p + 20), wire::GetU32(p + 24)}};
    return true;
  }
};
}  // namespace mr::link
