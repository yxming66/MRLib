#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#include "component/ahrs.h"
#include "device/device.h"
#include "bsp/gpio.h"
#include "bsp/spi.h"

typedef struct {
  struct {
    float x;
    float y;
    float z;
  } gyro_offset; /* 陀螺仪偏置 */
} BMI088_Cali_t; /* BMI088校准数据 */

typedef struct {
  DEVICE_Header_t header;
  AHRS_Accl_t accl;
  AHRS_Gyro_t gyro;

  float temp; /* 温度 */

  const BMI088_Cali_t *cali;
} BMI088_t;

typedef struct {
  BSP_SPI_t spi;
  BSP_GPIO_t accl_cs;
  BSP_GPIO_t gyro_cs;
  BSP_GPIO_t accl_int;
  BSP_GPIO_t gyro_int;
} BMI088_Config_t;

typedef struct {
  volatile uint32_t stage;
  volatile int8_t last_result;
  volatile uint8_t accel_chip_id;
  volatile uint8_t gyro_chip_id;
  volatile uint8_t spi_valid;
  volatile uint8_t pins_valid;
} BMI088_Debug_t;

extern BMI088_Debug_t g_bmi088_debug;

/* Single instance/task, exclusive SPI bus. Config is copied, calibration stays
 * valid. Board supplies two output CS and two EXTI inputs, initially masked.
 * No heap allocation. Does not support runtime rebinding or a second instance. */
int8_t BMI088_Init(BMI088_t *bmi088, const BMI088_Cali_t *cali,
                   const BMI088_Config_t *config);

bool BMI088_GyroStable(AHRS_Gyro_t *gyro);

/* Sensor use right-handed coordinate system. */
/*
                x < R(logo)
                        y
                UP is z
        All implementation should follow this rule.
 */
uint32_t BMI088_WaitNew(uint32_t timeout_ms);

/*
  BMI088的Accl和Gyro共用同一个DMA通道，所以一次只能读一个传感器。
  即BMI088_AcclStartDmaRecv() 和 BMI088_AcclWaitDmaCplt() 中间不能
  出现 BMI088_GyroStartDmaRecv()。
*/
int8_t BMI088_AcclStartDmaRecv();
uint32_t BMI088_AcclWaitDmaCplt(uint32_t timeout_ms);
int8_t BMI088_GyroStartDmaRecv();
uint32_t BMI088_GyroWaitDmaCplt(uint32_t timeout_ms);
bool BMI088_ReadFrameNonBlocking(uint32_t timeout_ms);
int8_t BMI088_ParseAccl(BMI088_t *bmi088);
int8_t BMI088_ParseGyro(BMI088_t *bmi088);
float BMI088_GetUpdateFreq(BMI088_t *bmi088);

#ifdef __cplusplus
}
#endif
