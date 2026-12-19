#pragma once

#include <cstdint>
#include "cmsis_os2.h"

namespace mr::task {
// CMSIS-RTOS2 task shell, used with the project's FreeRTOS kernel.
// Application callbacks run only in this task. They must not throw or block
// beyond the control period. All borrowed strings/context must outlive it.
enum class TaskFault { kInitFailed, kStepFailed, kDeadlineMissed, kDelayFailed };
enum class TaskPhase : uint8_t { NotCreated, Created, Initializing, Running, Retrying, Exited, CreateFailed };
struct TaskHealth {
  TaskPhase phase = TaskPhase::NotCreated;
  uint32_t heartbeat = 0;       // 进入 Step 的次数，包含失败的尝试。
  uint32_t last_step_tick = 0;  // 内核 tick，非毫秒。
  uint32_t fault_count = 0;
  uint32_t missed_deadlines = 0;
  TaskFault first_fault{};      // fault_count > 0 时有效。
  TaskFault last_fault{};
};
struct TaskHooks {
  void* context = nullptr;
  bool (*init)(void*) = nullptr;
  bool (*step)(void*, float dt_s) = nullptr;
  void (*fault)(void*, TaskFault) = nullptr;
};
struct PeriodicTaskConfig {
  const char* name;
  uint32_t period_us;
  uint32_t stack_bytes;  // CMSIS uses bytes, not FreeRTOS StackType_t words.
  osPriority_t priority;
  bool retry_on_fault = false;
};

class PeriodicTask final {
 public:
  // 仅拥有者任务或静止时读取。跨线程由 app 通过受保护快照传递。
  const TaskHealth& health() const { return health_; }
  PeriodicTask() = default;
  PeriodicTask(const PeriodicTask&) = delete;
  PeriodicTask& operator=(const PeriodicTask&) = delete;

  // 在内核 Ready 或 Running 状态，由单一创建者在任务上下文调用一次。
  // Running 时新线程可能在 Create 返回前运行，所有依赖必须先准备好；
  // 不依赖调度器启动前的隐式屏障。对象、回调上下文和静态存储须持续有效。
  // 项目提供静态控制块与栈，不回退到堆分配，不支持并发 Create。
  bool Create(const PeriodicTaskConfig& config, TaskHooks hooks,
              const osThreadAttr_t& storage) {
    if (created_) return false;
    health_ = {};
    health_.phase = TaskPhase::CreateFailed;
    const auto state = osKernelGetState();
    if ((state != osKernelReady && state != osKernelRunning) || !config.name ||
        !config.name[0] || !config.period_us || config.stack_bytes < 512u ||
        config.stack_bytes % 8u || !hooks.init || !hooks.step || !hooks.fault ||
        !storage.cb_mem || !storage.cb_size || !storage.stack_mem ||
        storage.stack_size < config.stack_bytes ||
        reinterpret_cast<uintptr_t>(storage.stack_mem) % 8u)
      return false;
    const uint64_t scaled = uint64_t{config.period_us} * osKernelGetTickFreq();
    if (!scaled || scaled % 1000000u || scaled / 1000000u >= 0x80000000u)
      return false;  // Reject sub-tick and rounded periods.
    period_ticks_ = static_cast<uint32_t>(scaled / 1000000u);
    dt_s_ = static_cast<float>(config.period_us) / 1000000.0f;
    retry_on_fault_ = config.retry_on_fault;
    hooks_ = hooks;
    osThreadAttr_t attr{};
    attr.name = config.name;
    attr.stack_size = config.stack_bytes;
    attr.priority = config.priority;
    attr.cb_mem = storage.cb_mem;
    attr.cb_size = storage.cb_size;
    attr.stack_mem = storage.stack_mem;
    // 在发布线程入口前完成配置；新线程可立即抢占创建者。
    health_.phase = TaskPhase::Created;
    created_ = true;
    handle_ = osThreadNew(Entry, this, &attr);
    created_ = handle_ != nullptr;
    if (!created_) health_.phase = TaskPhase::CreateFailed;
    return created_;
  }

 private:
  static void Entry(void* context) { static_cast<PeriodicTask*>(context)->Run(); }
  [[noreturn]] void Fail(TaskFault reason) {
    Report(reason, TaskPhase::Exited);
    osThreadExit();  // No automatic restart or replay of missed control cycles.
    for (;;) (void)osDelay(1u);  // Defensive fallback if a nonconforming port returns.
  }
  void Report(TaskFault reason, TaskPhase phase = TaskPhase::Retrying) {
    health_.phase = phase;
    if (!health_.fault_count++) health_.first_fault = reason;
    health_.last_fault = reason;
    if (reason == TaskFault::kDeadlineMissed) ++health_.missed_deadlines;
    hooks_.fault(hooks_.context, reason);
  }
  void WaitBeforeRetry() {
    const uint32_t retry_tick = osKernelGetTickCount() + period_ticks_;
    if (osDelayUntil(retry_tick) != osOK) {
      Report(TaskFault::kDelayFailed);
      (void)osDelay(1u);
    }
  }
  void Run() {
    uint32_t next = osKernelGetTickCount();
    bool initialized = false;
    for (;;) {
      if (!initialized) {
        health_.phase = TaskPhase::Initializing;
        if (!hooks_.init(hooks_.context)) {
          if (!retry_on_fault_) Fail(TaskFault::kInitFailed);
          Report(TaskFault::kInitFailed);
          WaitBeforeRetry();
          continue;
        }
        initialized = true;
        next = osKernelGetTickCount();
      }
      next += period_ticks_;
      health_.phase = TaskPhase::Running;
      ++health_.heartbeat;
      health_.last_step_tick = osKernelGetTickCount();
      if (!hooks_.step(hooks_.context, dt_s_)) {
        if (!retry_on_fault_) Fail(TaskFault::kStepFailed);
        Report(TaskFault::kStepFailed);
        WaitBeforeRetry();
        next = osKernelGetTickCount();
        continue;
      }
      const uint32_t remaining = next - osKernelGetTickCount();
      if (!remaining || remaining >= 0x80000000u) {
        if (!retry_on_fault_) Fail(TaskFault::kDeadlineMissed);
        Report(TaskFault::kDeadlineMissed);
        WaitBeforeRetry();
        next = osKernelGetTickCount();
        continue;
      }
      if (osDelayUntil(next) != osOK) {
        if (!retry_on_fault_) Fail(TaskFault::kDelayFailed);
        Report(TaskFault::kDelayFailed);
        (void)osDelay(1u);
        next = osKernelGetTickCount();
      }
    }
  }
  TaskHealth health_{};
  TaskHooks hooks_{};
  osThreadId_t handle_ = nullptr;
  uint32_t period_ticks_ = 0;
  float dt_s_ = 0;
  bool created_ = false;
  bool retry_on_fault_ = false;
};
}  // namespace mr::task
