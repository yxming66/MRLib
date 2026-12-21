#pragma once

/*
 * Board selection for the H723 starting profile.
 * CubeMX owns the physical pin mux, GPIO mode, DMA stream, IRQ and baud/rate.
 * This file only maps the project endpoint names to generated HAL handles and
 * generated GPIO names. Set an availability macro to 0 when CubeMX does not
 * generate that peripheral handle.
 */

/* CubeMX-generated FDCAN handles that exist on this board. Keep every
 * initialized FDCAN enabled here so the shared message RAM layout is checked. */
#define MR_BOARD_FDCAN1_AVAILABLE 1
#define MR_BOARD_FDCAN2_AVAILABLE 1
#define MR_BOARD_FDCAN3_AVAILABLE 1
#define MR_BOARD_FDCAN1_REGISTER 1
#define MR_BOARD_FDCAN2_REGISTER 1
#define MR_BOARD_FDCAN3_REGISTER 1
#define MR_BOARD_FDCAN1_NAME "fdcan1"
#define MR_BOARD_FDCAN2_NAME "fdcan2"
#define MR_BOARD_FDCAN3_NAME "fdcan3"
#define MR_BOARD_FDCAN1_FIFO BSP_FDCAN_RX_FIFO0
#define MR_BOARD_FDCAN2_FIFO BSP_FDCAN_RX_FIFO0
#define MR_BOARD_FDCAN3_FIFO BSP_FDCAN_RX_FIFO1
/* Expected CubeMX filter allocations. The adapter installs filter index 0. */
#define MR_BOARD_FDCAN1_STD_FILTERS 1u
#define MR_BOARD_FDCAN1_EXT_FILTERS 0u
#define MR_BOARD_FDCAN2_STD_FILTERS 1u
#define MR_BOARD_FDCAN2_EXT_FILTERS 0u
#define MR_BOARD_FDCAN3_STD_FILTERS 1u
#define MR_BOARD_FDCAN3_EXT_FILTERS 1u

/* CubeMX-generated UART handles. Availability is independent of DR16 use. */
#define MR_BOARD_UART1_AVAILABLE 1
#define MR_BOARD_UART2_AVAILABLE 0
#define MR_BOARD_UART3_AVAILABLE 0
#define MR_BOARD_UART4_AVAILABLE 0
#define MR_BOARD_UART5_AVAILABLE 1
#define MR_BOARD_UART6_AVAILABLE 0
#define MR_BOARD_UART7_AVAILABLE 0
#define MR_BOARD_UART8_AVAILABLE 0
#define MR_BOARD_UART9_AVAILABLE 0
#define MR_BOARD_UART10_AVAILABLE 0
#define MR_BOARD_UART1_NAME "usart1"
#define MR_BOARD_UART2_NAME "usart2"
#define MR_BOARD_UART3_NAME "usart3"
#define MR_BOARD_UART4_NAME "uart4"
#define MR_BOARD_UART5_NAME "uart5"
#define MR_BOARD_UART6_NAME "usart6"
#define MR_BOARD_UART7_NAME "uart7"
#define MR_BOARD_UART8_NAME "uart8"
#define MR_BOARD_UART9_NAME "uart9"
#define MR_BOARD_UART10_NAME "uart10"

/* CubeMX-generated SPI handles. Enable only handles present in spi.h. */
#define MR_BOARD_SPI1_AVAILABLE 0
#define MR_BOARD_SPI2_AVAILABLE 1
#define MR_BOARD_SPI3_AVAILABLE 0
#define MR_BOARD_SPI4_AVAILABLE 0
#define MR_BOARD_SPI5_AVAILABLE 0
#define MR_BOARD_SPI6_AVAILABLE 0
#define MR_BOARD_SPI1_NAME "spi1"
#define MR_BOARD_SPI2_NAME "spi2"
#define MR_BOARD_SPI3_NAME "spi3"
#define MR_BOARD_SPI4_NAME "spi4"
#define MR_BOARD_SPI5_NAME "spi5"
#define MR_BOARD_SPI6_NAME "spi6"

/* BMI088 GPIO identifiers from CubeMX main.h. Change these when pin labels
 * differ; electrical configuration remains in CubeMX-generated GPIO init. */
#define MR_BOARD_IMU_ACCEL_CS_PORT ACCL_CS_GPIO_Port
#define MR_BOARD_IMU_ACCEL_CS_PIN ACCL_CS_Pin
#define MR_BOARD_IMU_GYRO_CS_PORT GYRO_CS_GPIO_Port
#define MR_BOARD_IMU_GYRO_CS_PIN GYRO_CS_Pin
#define MR_BOARD_IMU_ACCEL_INT_PORT ACCL_INT_GPIO_Port
#define MR_BOARD_IMU_ACCEL_INT_PIN ACCL_INT_Pin
#define MR_BOARD_IMU_GYRO_INT_PORT GYRO_INT_GPIO_Port
#define MR_BOARD_IMU_GYRO_INT_PIN GYRO_INT_Pin

/* The sample time source and PWM table are H723-specific. When changing the
 * timer or clock tree, edit board/time_source.c and board/pwm_endpoints.c. */

/* App purpose to physical BSP endpoint mapping. bindings.hpp consumes these
 * names so each role is changed here once, not independently in C++ app code. */
#define MR_BOARD_CHASSIS_CAN_NAME MR_BOARD_FDCAN1_NAME
#define MR_BOARD_GIMBAL_CAN_NAME MR_BOARD_FDCAN2_NAME
#define MR_BOARD_SHOOT_CAN_NAME MR_BOARD_FDCAN3_NAME
#define MR_BOARD_TELEMETRY_UART_NAME MR_BOARD_UART1_NAME
#define MR_BOARD_REMOTE_UART_NAME MR_BOARD_UART5_NAME
#define MR_BOARD_IMU_SPI_NAME MR_BOARD_SPI2_NAME
#define MR_BOARD_ACCEL_CS_NAME "accel_cs"
#define MR_BOARD_GYRO_CS_NAME "gyro_cs"
#define MR_BOARD_ACCEL_INT_NAME "accel_int"
#define MR_BOARD_GYRO_INT_NAME "gyro_int"
#define MR_BOARD_BUZZER_PWM_NAME "buzzer"
#define MR_BOARD_TIM3_CH2_PWM_NAME "tim3_ch2"
#define MR_BOARD_TIM3_CH4_PWM_NAME "tim3_ch4"
