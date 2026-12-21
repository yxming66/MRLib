#include "board/task_stack.h"
#include "app/app_init.h"
#if APP_EXAMPLE_ENABLE_CHASSIS
#include "app/chassis_task.hpp"
#endif
#if APP_EXAMPLE_ENABLE_GIMBAL
#include "app/gimbal_task.hpp"
#endif
#if APP_EXAMPLE_ENABLE_IMU
#include "app/imu_task.hpp"
#endif
#if APP_EXAMPLE_ENABLE_SHOOT
#include "app/shoot.hpp"
#endif
#if APP_EXAMPLE_ENABLE_DR16
#include "app/remote_control_task.hpp"
#include "board/bindings.hpp"
#include "bsp/uart.h"
#endif
#include "bsp/fdcan.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"

volatile App_Diagnostics g_app{APP_NOT_STARTED, BSP_ERR, BSP_ERR, 0, 0, 0};

namespace {
[[maybe_unused]] void Record(uint8_t bit, bool created, App_State error) {
  if (created) g_app.created_mask |= bit;
  else {
    g_app.failed_mask |= bit;
    if (g_app.state == APP_INITIALIZING) g_app.state = error;
  }
}

void Task_Init(void*) {
  g_app.state = APP_INITIALIZING;
#if APP_EXAMPLE_ENABLE_CHASSIS || APP_EXAMPLE_ENABLE_GIMBAL || APP_EXAMPLE_ENABLE_SHOOT
  g_app.can_init_result = BSP_FDCAN_Init();
  const bool can_ready = g_app.can_init_result == BSP_OK;
  if (!can_ready) g_app.state = APP_CAN_INIT_FAILED;
#else
  g_app.can_init_result = BSP_OK;
  const bool can_ready = true;
  (void)can_ready;
#endif
#if APP_EXAMPLE_ENABLE_DR16
  Record(APP_REMOTE, app::RemoteControlTask::Instance().Start(
      BSP_UART_FindEndpoint(board::bindings::kRemoteUart)), APP_REMOTE_TASK_CREATE_FAILED);
#endif
#if APP_EXAMPLE_ENABLE_IMU
  Record(APP_IMU, app::imu::CreateTask(), APP_IMU_TASK_CREATE_FAILED);
#endif
#if APP_EXAMPLE_ENABLE_CHASSIS
  if (can_ready) Record(APP_CHASSIS, app::CreateChassisTask(), APP_CHASSIS_TASK_CREATE_FAILED);
  else g_app.blocked_mask |= APP_CHASSIS;
#endif
#if APP_EXAMPLE_ENABLE_GIMBAL
  if (can_ready) Record(APP_GIMBAL, app::CreateGimbalTask(), APP_GIMBAL_TASK_CREATE_FAILED);
  else g_app.blocked_mask |= APP_GIMBAL;
#endif
#if APP_EXAMPLE_ENABLE_SHOOT
  if (can_ready) Record(APP_SHOOT, app::shoot::CreateShootTask(), APP_SHOOT_TASK_CREATE_FAILED);
  else g_app.blocked_mask |= APP_SHOOT;
#endif
  if (g_app.state == APP_INITIALIZING) g_app.state = APP_TASKS_CREATED;
  osThreadExit();
}
}  // namespace

extern "C" int App_CreateInitTask(void) {
  static StaticTask_t control;
  static BOARD_TASK_STACK StackType_t stack[2048 / sizeof(StackType_t)];
  static osThreadId_t thread = nullptr;
  if (thread || osKernelGetState() != osKernelReady) return 0;
  osThreadAttr_t attributes{};
  attributes.name = "Task_Init";
  attributes.priority = osPriorityHigh;
  attributes.cb_mem = &control;
  attributes.cb_size = sizeof(control);
  attributes.stack_mem = stack;
  attributes.stack_size = sizeof(stack);
  thread = osThreadNew(Task_Init, nullptr, &attributes);
  return thread != nullptr;
}
