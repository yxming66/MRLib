#include "board/gpio_endpoints.h"
#include "board/board_config.h"
#include "bsp/gpio.h"
#include "main.h"

int Board_RegisterGpioEndpoints(void) {
  /* Register only; CubeMX remains responsible for pin mode, speed and EXTI. */
  const BSP_GPIO_Endpoint_t endpoints[] = {
      {MR_BOARD_ACCEL_CS_NAME, MR_BOARD_IMU_ACCEL_CS_PORT, MR_BOARD_IMU_ACCEL_CS_PIN, BSP_GPIO_OUTPUT},
      {MR_BOARD_GYRO_CS_NAME, MR_BOARD_IMU_GYRO_CS_PORT, MR_BOARD_IMU_GYRO_CS_PIN, BSP_GPIO_OUTPUT},
      {MR_BOARD_ACCEL_INT_NAME, MR_BOARD_IMU_ACCEL_INT_PORT, MR_BOARD_IMU_ACCEL_INT_PIN, BSP_GPIO_EXTI},
      {MR_BOARD_GYRO_INT_NAME, MR_BOARD_IMU_GYRO_INT_PORT, MR_BOARD_IMU_GYRO_INT_PIN, BSP_GPIO_EXTI},
  };
  return BSP_GPIO_Configure(endpoints, sizeof(endpoints) / sizeof(endpoints[0])) == BSP_OK;
}
