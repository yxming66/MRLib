#pragma once
#include <cstdint>

namespace mr::module {
// 本周期只读诊断。bit i 与配置中的第 i 个执行器对应，不承担控制策略。
struct ActuatorHealth {
  uint32_t registered_mask = 0;  // 成功取得设备资源。
  uint32_t online_mask = 0;      // 设备报告在线，未必满足本机构的时效和限位要求。
  uint32_t valid_mask = 0;       // 通过本机构校验的测量值，不含替代数据。
  uint32_t enabled_mask = 0;     // 机构准许动作；需回执的轴还必须确认使能。
  uint32_t submitted_mask = 0;   // CommitCommand 成功；RM 还需外部 Flush。
  uint32_t fault_mask = 0;       // 注册、反馈、保护或输出错误，等待正常回执不算错误。
  bool ready(uint32_t required) const {
    return required && ((valid_mask & enabled_mask & ~fault_mask) & required) == required;
  }
};
}  // namespace mr::module
