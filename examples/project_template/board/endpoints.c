#include "board/endpoints.h"
#include <stdint.h>
#include "board/dma_policy.h"
#if APP_EXAMPLE_ENABLE_CHASSIS || APP_EXAMPLE_ENABLE_GIMBAL || APP_EXAMPLE_ENABLE_SHOOT
#include "board/fdcan_endpoints.h"
#endif
#if APP_EXAMPLE_ENABLE_DR16 || APP_EXAMPLE_ENABLE_UART_ENDPOINTS
#include "board/uart_endpoints.h"
#endif
#if APP_EXAMPLE_ENABLE_IMU || APP_EXAMPLE_ENABLE_GPIO_ENDPOINTS
#include "board/gpio_endpoints.h"
#endif
#if APP_EXAMPLE_ENABLE_IMU || APP_EXAMPLE_ENABLE_SPI_ENDPOINTS
#include "board/spi_endpoints.h"
#endif
#if APP_EXAMPLE_ENABLE_PWM_ENDPOINTS
#include "board/pwm_endpoints.h"
#endif

/* Call after all CubeMX MX_*_Init functions and before starting the scheduler. */
extern unsigned char __mr_stack_start__[], __mr_stack_end__[];
int Board_RegisterEndpoints(void) {
  if ((uintptr_t)__mr_stack_start__ >= (uintptr_t)__mr_stack_end__) return 0;
#if APP_EXAMPLE_ENABLE_CHASSIS || APP_EXAMPLE_ENABLE_GIMBAL || APP_EXAMPLE_ENABLE_SHOOT
  if (!Board_RegisterFdcanEndpoints()) return 0;
#endif
#if APP_EXAMPLE_ENABLE_DR16 || APP_EXAMPLE_ENABLE_IMU || \
    APP_EXAMPLE_ENABLE_UART_ENDPOINTS || APP_EXAMPLE_ENABLE_SPI_ENDPOINTS
  if (!Board_ConfigureDma()) return 0;
#endif
#if APP_EXAMPLE_ENABLE_DR16 || APP_EXAMPLE_ENABLE_UART_ENDPOINTS
  if (!Board_RegisterUartEndpoints()) return 0;
#endif
#if APP_EXAMPLE_ENABLE_IMU || APP_EXAMPLE_ENABLE_GPIO_ENDPOINTS
  if (!Board_RegisterGpioEndpoints()) return 0;
#endif
#if APP_EXAMPLE_ENABLE_IMU || APP_EXAMPLE_ENABLE_SPI_ENDPOINTS
  if (!Board_RegisterSpiEndpoints()) return 0;
#endif
#if APP_EXAMPLE_ENABLE_PWM_ENDPOINTS
  if (!Board_RegisterPwmEndpoints()) return 0;
#endif
  return 1;
}
