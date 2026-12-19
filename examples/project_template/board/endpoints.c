#include "board/endpoints.h"
#include <stdint.h>
#include "board/fdcan_endpoints.h"
#include "board/dma_policy.h"
#include "board/uart_endpoints.h"
#include "board/gpio_endpoints.h"
#include "board/spi_endpoints.h"

// Cube 完成所有 MX_*_Init 后、启动调度器前调用一次。
extern unsigned char __mr_stack_start__[], __mr_stack_end__[];
int Board_RegisterEndpoints(void) {
  if ((uintptr_t)__mr_stack_start__ >= (uintptr_t)__mr_stack_end__) return 0;
  if (!Board_RegisterFdcanEndpoints()) return 0;
#if APP_EXAMPLE_ENABLE_DR16 || APP_EXAMPLE_ENABLE_IMU
  if (!Board_ConfigureDma()) return 0;
#endif
#if APP_EXAMPLE_ENABLE_DR16
  if (!Board_RegisterUartEndpoints()) return 0;
#endif
#if APP_EXAMPLE_ENABLE_IMU
  if (!Board_RegisterGpioEndpoints() || !Board_RegisterSpiEndpoints()) return 0;
#endif
  return 1;
}
