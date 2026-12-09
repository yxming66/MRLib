#pragma once

#include <cstdint>
#include "app/app_messages.hpp"
#include "bsp/uart.h"
#include "device/dr16.h"
#include "FreeRTOS.h"
#include "cmsis_os2.h"

namespace app {
// 调试观察变量：取消下面的定义可关闭项目遥控快照。
#define APP_DEBUG_REMOTE_TASK
// DR16 以任务通知等待 UART DMA，因此使用独立阻塞任务，不占用快周期控制任务。
class RemoteControlTask final {
 public:
  static RemoteControlTask& Instance();
  RemoteControlTask(const RemoteControlTask&) = delete;
  RemoteControlTask& operator=(const RemoteControlTask&) = delete;

  bool Start(BSP_UART_t uart);
  bool ReadLatest(RemoteInput& input) const;

#ifdef APP_DEBUG_REMOTE_TASK
  struct RemoteControlDebug {
    uint32_t updated_ms;
    uint32_t heartbeat;
    uint32_t sequence;

    float ch_r_x;
    float ch_r_y;
    float ch_l_x;
    float ch_l_y;
    float ch_res;
    uint8_t sw_r;
    uint8_t sw_l;
  };
#endif

 private:
  RemoteControlTask() = default;
  static void Entry(void* context);
  [[noreturn]] void Run();
  void PublishOffline();
  void StoreLatest(const RemoteInput& input);
  RemoteSwitch ConvertSwitch(DR16_SwitchPos_t position) const;

  BSP_UART_t uart_ = BSP_UART_ERR;
  DR16_t receiver_{};
  StaticTask_t control_{};
  uint32_t sequence_ = 0;
  RemoteInput latest_input_{};
  bool have_latest_input_ = false;
  bool started_ = false;
};

#ifdef APP_DEBUG_REMOTE_TASK
extern volatile RemoteControlTask::RemoteControlDebug g_remote_control_debug;
#endif
}  // namespace app
