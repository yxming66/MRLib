#ifndef MRLIB_APP_REMOTE_TASK
#define MRLIB_APP_REMOTE_TASK 1
#endif
#include "app/remote_control_task.hpp"
#include "app/robot_config.hpp"

#include "bsp/time.h"
#include "device/device.h"
#include "task.h"

namespace app {
namespace {
alignas(8) __attribute__((section(".ram_d1")))
StackType_t g_remote_control_stack[params::remote::kStackBytes / sizeof(StackType_t)];
}

#ifdef APP_DEBUG_REMOTE_TASK
volatile RemoteControlTask::RemoteControlDebug g_remote_control_debug{};

namespace {
void UpdateRemoteDebug(const RemoteInput& input, const DR16_Data_t* data) {
  auto& debug = g_remote_control_debug;
  debug.updated_ms = input.updated_ms;
  ++debug.heartbeat;
  debug.sequence = input.sequence;
  debug.ch_r_x = data ? data->ch_r_x : 0.0f;
  debug.ch_r_y = data ? data->ch_r_y : 0.0f;
  debug.ch_l_x = data ? data->ch_l_x : 0.0f;
  debug.ch_l_y = data ? data->ch_l_y : 0.0f;
  debug.ch_res = data ? data->ch_res : 0.0f;
  debug.sw_r = data ? static_cast<uint8_t>(data->sw_r) : 0;
  debug.sw_l = data ? static_cast<uint8_t>(data->sw_l) : 0;
}
}  // namespace
#endif
}

namespace app {

RemoteControlTask& RemoteControlTask::Instance() {
  static RemoteControlTask task;
  return task;
}

bool RemoteControlTask::Start(BSP_UART_t uart) {
  if (started_ || uart == BSP_UART_ERR || !BSP_UART_GetHandle(uart) ||
      osKernelGetState() != osKernelRunning)
    return false;
  uart_ = uart;
  osThreadAttr_t attributes{};
  attributes.name = "Task_RemoteControl";
  attributes.priority = osPriorityAboveNormal;
  attributes.cb_mem = &control_;
  attributes.cb_size = sizeof(control_);
  attributes.stack_mem = g_remote_control_stack;
  attributes.stack_size = sizeof(g_remote_control_stack);
  started_ = osThreadNew(Entry, this, &attributes) != nullptr;
  return started_;
}

bool RemoteControlTask::ReadLatest(RemoteInput& input) const {
  taskENTER_CRITICAL();
  const bool available = have_latest_input_;
  input = latest_input_;
  taskEXIT_CRITICAL();
  return available;
}

void RemoteControlTask::StoreLatest(const RemoteInput& input) {
  taskENTER_CRITICAL();
  latest_input_ = input;
  have_latest_input_ = true;
  taskEXIT_CRITICAL();
}

void RemoteControlTask::Entry(void* context) {
  static_cast<RemoteControlTask*>(context)->Run();
}

[[noreturn]] void RemoteControlTask::Run() {
  // DR16_Init 保存当前任务 ID，供 UART ISR 完成回调通知。
  if (DR16_Init(&receiver_, uart_) != DEVICE_OK) {
    PublishOffline();
    osThreadExit();
    for (;;) (void)osDelay(params::remote::kOfflineRetryTicks);
  }

  for (;;) {
    if (DR16_StartDmaRecv(&receiver_) != DEVICE_OK)
      DR16_Service(&receiver_);
    if (DR16_WaitDmaCplt(params::remote::kDmaTimeoutMs) && DR16_ParseData(&receiver_) == DEVICE_OK) {
      const DR16_Data_t& data = receiver_.data;
      const RemoteInput input{
          data.ch_l_x, data.ch_l_y, data.ch_r_x, data.ch_r_y, data.ch_res,
          ConvertSwitch(data.sw_l), ConvertSwitch(data.sw_r),
          BSP_TIME_Get_ms(), ++sequence_, true};
#ifdef APP_DEBUG_REMOTE_TASK
      UpdateRemoteDebug(input, &data);
#endif
      StoreLatest(input);
      continue;
    }

    (void)DR16_Offline(&receiver_);
    PublishOffline();
    (void)osDelay(params::remote::kOfflineRetryTicks);
  }
}

void RemoteControlTask::PublishOffline() {
  RemoteInput input{};
  input.updated_ms = BSP_TIME_Get_ms();
  input.sequence = ++sequence_;
  input.online = false;
#ifdef APP_DEBUG_REMOTE_TASK
  UpdateRemoteDebug(input, nullptr);
#endif
  StoreLatest(input);
}

RemoteSwitch RemoteControlTask::ConvertSwitch(DR16_SwitchPos_t position) const {
  switch (position) {
    case DR16_SW_UP: return RemoteSwitch::kUp;
    case DR16_SW_MID: return RemoteSwitch::kMiddle;
    case DR16_SW_DOWN: return RemoteSwitch::kDown;
    default: return RemoteSwitch::kUnknown;
  }
}
}  // namespace app
