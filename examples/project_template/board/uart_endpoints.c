#include "board/uart_endpoints.h"
#include "board/board_config.h"
#include "bsp/uart.h"
#include "usart.h"

int Board_RegisterUartEndpoints(void) {
#if MR_BOARD_UART1_AVAILABLE || MR_BOARD_UART2_AVAILABLE || MR_BOARD_UART3_AVAILABLE || \
    MR_BOARD_UART4_AVAILABLE || MR_BOARD_UART5_AVAILABLE || MR_BOARD_UART6_AVAILABLE || \
    MR_BOARD_UART7_AVAILABLE || MR_BOARD_UART8_AVAILABLE || MR_BOARD_UART9_AVAILABLE || MR_BOARD_UART10_AVAILABLE
  /* UART mode, baud, DMA, IRQ and pin mux are configured by CubeMX. */
  const BSP_UART_Endpoint_t endpoints[] = {
#if MR_BOARD_UART1_AVAILABLE
      {MR_BOARD_UART1_NAME, &huart1},
#endif
#if MR_BOARD_UART2_AVAILABLE
      {MR_BOARD_UART2_NAME, &huart2},
#endif
#if MR_BOARD_UART3_AVAILABLE
      {MR_BOARD_UART3_NAME, &huart3},
#endif
#if MR_BOARD_UART4_AVAILABLE
      {MR_BOARD_UART4_NAME, &huart4},
#endif
#if MR_BOARD_UART5_AVAILABLE
      {MR_BOARD_UART5_NAME, &huart5},
#endif
#if MR_BOARD_UART6_AVAILABLE
      {MR_BOARD_UART6_NAME, &huart6},
#endif
#if MR_BOARD_UART7_AVAILABLE
      {MR_BOARD_UART7_NAME, &huart7},
#endif
#if MR_BOARD_UART8_AVAILABLE
      {MR_BOARD_UART8_NAME, &huart8},
#endif
#if MR_BOARD_UART9_AVAILABLE
      {MR_BOARD_UART9_NAME, &huart9},
#endif
#if MR_BOARD_UART10_AVAILABLE
      {MR_BOARD_UART10_NAME, &huart10},
#endif
  };
  return BSP_UART_Configure(endpoints, sizeof(endpoints) / sizeof(endpoints[0])) == BSP_OK;
#else
  return 0;
#endif
}
