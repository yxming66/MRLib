#pragma once
#include <cstdint>

namespace cmd {
// 只描述本次仲裁；发布成功表示 Sink 接受了命令，不代表设备已执行。
enum class Decision : uint8_t { NotRun, Selected, Hold, Safe, Default };
enum class Reason : uint8_t { None, NoCandidate, Conflict, GlobalStop, ConfigurationError };
struct OutputStatus {
  uint32_t route_id = 0;         // 0 表示没有获胜者；未指定 id 时按声明顺序从 1 编号。
  uint32_t generated_ms = 0;     // 本次 tick 的本地时刻。
  uint32_t source_received_ms = 0;  // 多输入取最旧的必需样本；仅 timestamp_valid 时有效。
  Decision decision = Decision::NotRun;
  Reason reason = Reason::None;
  bool timestamp_valid = false;
  bool published = false;       // 区分尚未调用 publish 和 Sink 返回失败。
  bool publish_ok = false;
};

}  // namespace cmd
