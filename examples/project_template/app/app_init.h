#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
/* MX_FREERTOS_Init calls this before scheduling; it only creates Task_Init. */
int App_CreateInitTask(void);
typedef enum {
  APP_NOT_STARTED = 0,
  APP_INITIALIZING,
  APP_TASKS_CREATED,
  APP_CMD_CENTER_INIT_FAILED,
  APP_REMOTE_TASK_CREATE_FAILED,
  APP_CAN_INIT_FAILED,
  APP_CHASSIS_TASK_CREATE_FAILED,
  APP_CHASSIS_FEEDBACK_REGISTER_FAILED,
  APP_CHASSIS_DEADLINE_MISSED,
  APP_CHASSIS_DELAY_FAILED,
  APP_IMU_TASK_CREATE_FAILED,
  APP_SHOOT_TASK_CREATE_FAILED,
  APP_GIMBAL_TASK_CREATE_FAILED
} App_State;
enum { APP_REMOTE = 1, APP_IMU = 2, APP_CHASSIS = 4, APP_GIMBAL = 8, APP_SHOOT = 16 };
typedef struct {
  App_State state;
  int8_t can_init_result;
  int8_t chassis_registration_result;
  uint8_t created_mask;  /* osThreadNew succeeded; it does not indicate feedback. */
  uint8_t failed_mask;
  uint8_t blocked_mask;  /* A shared resource failed before task creation. */
} App_Diagnostics;
/* Debugger observation only; exchange live application data through task APIs. */
extern volatile App_Diagnostics g_app;
#ifdef __cplusplus
}
#endif
