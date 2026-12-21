#pragma once
#include "board/board_config.h"
// 功能用途到 BSP 端点的绑定。对应名称必须由 *_endpoints.c 登记。
namespace board::bindings {
inline constexpr const char* kGimbalCan = MR_BOARD_GIMBAL_CAN_NAME;
inline constexpr const char* kShootCan = MR_BOARD_SHOOT_CAN_NAME;
inline constexpr const char* kChassisCan = MR_BOARD_CHASSIS_CAN_NAME;
inline constexpr const char* kTelemetryUart = MR_BOARD_TELEMETRY_UART_NAME;
inline constexpr const char* kRemoteUart = MR_BOARD_REMOTE_UART_NAME;
inline constexpr const char* kImuSpi = MR_BOARD_IMU_SPI_NAME;
inline constexpr const char* kAccelCs = MR_BOARD_ACCEL_CS_NAME;
inline constexpr const char* kGyroCs = MR_BOARD_GYRO_CS_NAME;
inline constexpr const char* kAccelInt = MR_BOARD_ACCEL_INT_NAME;
inline constexpr const char* kGyroInt = MR_BOARD_GYRO_INT_NAME;
inline constexpr const char* kBuzzerPwm = MR_BOARD_BUZZER_PWM_NAME;
}  // namespace board::bindings
