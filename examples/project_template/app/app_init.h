#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
/* MX_FREERTOS_Init 在调度器启动前调用，只创建 Task_Init。 */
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
  uint8_t created_mask;  /* 仅表示 osThreadNew 成功，非已获得反馈。 */
  uint8_t failed_mask;
  uint8_t blocked_mask;  /* 公共资源不可用，未尝试创建。 */
} App_Diagnostics;
/* 只供调试器查看。任务间读取业务状态使用 ReadChassisStatus。 */
extern volatile App_Diagnostics g_app;
#ifdef __cplusplus
}
#endif
