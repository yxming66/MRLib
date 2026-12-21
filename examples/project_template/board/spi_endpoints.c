#include "board/spi_endpoints.h"
#include "board/board_config.h"
#include "bsp/spi.h"
#include "spi.h"

int Board_RegisterSpiEndpoints(void) {
#if MR_BOARD_SPI1_AVAILABLE || MR_BOARD_SPI2_AVAILABLE || MR_BOARD_SPI3_AVAILABLE || \
    MR_BOARD_SPI4_AVAILABLE || MR_BOARD_SPI5_AVAILABLE || MR_BOARD_SPI6_AVAILABLE
  /* SPI mode and clock must satisfy the BSP_SPI contract and device datasheet. */
  const BSP_SPI_Endpoint_t endpoints[] = {
#if MR_BOARD_SPI1_AVAILABLE
      {MR_BOARD_SPI1_NAME, &hspi1},
#endif
#if MR_BOARD_SPI2_AVAILABLE
      {MR_BOARD_SPI2_NAME, &hspi2},
#endif
#if MR_BOARD_SPI3_AVAILABLE
      {MR_BOARD_SPI3_NAME, &hspi3},
#endif
#if MR_BOARD_SPI4_AVAILABLE
      {MR_BOARD_SPI4_NAME, &hspi4},
#endif
#if MR_BOARD_SPI5_AVAILABLE
      {MR_BOARD_SPI5_NAME, &hspi5},
#endif
#if MR_BOARD_SPI6_AVAILABLE
      {MR_BOARD_SPI6_NAME, &hspi6},
#endif
  };
  return BSP_SPI_Configure(endpoints, sizeof(endpoints) / sizeof(endpoints[0])) == BSP_OK;
#else
  return 0;
#endif
}
