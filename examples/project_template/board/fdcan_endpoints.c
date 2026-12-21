#include "board/fdcan_endpoints.h"
#include "board/board_config.h"
#include "bsp/fdcan.h"
#include "fdcan.h"

/* Check all CubeMX-initialized FDCAN RAM blocks, including buses with no app
 * consumer. H723 has one shared message RAM region for FDCAN1/2/3. */
static int ValidateRam(void) {
#if MR_BOARD_FDCAN1_AVAILABLE || MR_BOARD_FDCAN2_AVAILABLE || MR_BOARD_FDCAN3_AVAILABLE
  FDCAN_HandleTypeDef* all[] = {
#if MR_BOARD_FDCAN1_AVAILABLE
      &hfdcan1,
#endif
#if MR_BOARD_FDCAN2_AVAILABLE
      &hfdcan2,
#endif
#if MR_BOARD_FDCAN3_AVAILABLE
      &hfdcan3,
#endif
  };
  const unsigned count = sizeof(all) / sizeof(all[0]);
  for (unsigned i = 0; i < count; ++i) {
    const uint32_t start = all[i]->msgRam.StandardFilterSA;
    const uint32_t end = all[i]->msgRam.EndAddress;
    if (all[i]->State != HAL_FDCAN_STATE_READY || start < SRAMCAN_BASE ||
        start >= end || end > SRAMCAN_BASE + 0x2800u - 4u ||
        (start & 3u) || (end & 3u)) return 0;
    for (unsigned j = 0; j < i; ++j)
      if (start < all[j]->msgRam.EndAddress &&
          all[j]->msgRam.StandardFilterSA < end) return 0;
  }
  return 1;
#else
  return 0;
#endif
}

static int ConfigureFilters(FDCAN_HandleTypeDef* bus,
                            uint32_t fifo,
                            uint32_t expected_standard,
                            uint32_t expected_extended) {
  /* This minimal example reserves filter index 0 only. Increase this adapter
   * if the application needs multiple explicit hardware acceptance rules. */
  if (expected_standard > 1u || expected_extended > 1u ||
      bus->Init.StdFiltersNbr != expected_standard ||
      bus->Init.ExtFiltersNbr != expected_extended) return 0;
  FDCAN_FilterTypeDef filter = {0};
  filter.FilterIndex = 0;
  filter.FilterType = FDCAN_FILTER_MASK;
  filter.FilterConfig = fifo == FDCAN_RX_FIFO0
      ? FDCAN_FILTER_TO_RXFIFO0 : FDCAN_FILTER_TO_RXFIFO1;
  if (expected_standard) {
    filter.IdType = FDCAN_STANDARD_ID;
    /* Mask zero accepts standard data IDs; BSP subscriptions select consumers. */
    if (HAL_FDCAN_ConfigFilter(bus, &filter) != HAL_OK) return 0;
  }
  if (expected_extended) {
    filter.IdType = FDCAN_EXTENDED_ID;
    if (HAL_FDCAN_ConfigFilter(bus, &filter) != HAL_OK) return 0;
  }
  return HAL_FDCAN_ConfigGlobalFilter(bus, FDCAN_REJECT, FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) == HAL_OK;
}

int Board_RegisterFdcanEndpoints(void) {
  if (!ValidateRam()) return 0;
#if (MR_BOARD_FDCAN1_AVAILABLE && MR_BOARD_FDCAN1_REGISTER) || (MR_BOARD_FDCAN2_AVAILABLE && MR_BOARD_FDCAN2_REGISTER) || (MR_BOARD_FDCAN3_AVAILABLE && MR_BOARD_FDCAN3_REGISTER)
  const BSP_FDCAN_Endpoint_t endpoints[] = {
#if MR_BOARD_FDCAN1_AVAILABLE && MR_BOARD_FDCAN1_REGISTER
      {MR_BOARD_FDCAN1_NAME, &hfdcan1, MR_BOARD_FDCAN1_FIFO},
#endif
#if MR_BOARD_FDCAN2_AVAILABLE && MR_BOARD_FDCAN2_REGISTER
      {MR_BOARD_FDCAN2_NAME, &hfdcan2, MR_BOARD_FDCAN2_FIFO},
#endif
#if MR_BOARD_FDCAN3_AVAILABLE && MR_BOARD_FDCAN3_REGISTER
      {MR_BOARD_FDCAN3_NAME, &hfdcan3, MR_BOARD_FDCAN3_FIFO},
#endif
  };
  if (BSP_FDCAN_Configure(endpoints, sizeof(endpoints) / sizeof(endpoints[0])) != BSP_OK)
    return 0;
  int ok = 1;
#if MR_BOARD_FDCAN1_AVAILABLE && MR_BOARD_FDCAN1_REGISTER
  ok = ok && ConfigureFilters(&hfdcan1, MR_BOARD_FDCAN1_FIFO,
                              MR_BOARD_FDCAN1_STD_FILTERS, MR_BOARD_FDCAN1_EXT_FILTERS);
#endif
#if MR_BOARD_FDCAN2_AVAILABLE && MR_BOARD_FDCAN2_REGISTER
  ok = ok && ConfigureFilters(&hfdcan2, MR_BOARD_FDCAN2_FIFO,
                              MR_BOARD_FDCAN2_STD_FILTERS, MR_BOARD_FDCAN2_EXT_FILTERS);
#endif
#if MR_BOARD_FDCAN3_AVAILABLE && MR_BOARD_FDCAN3_REGISTER
  ok = ok && ConfigureFilters(&hfdcan3, MR_BOARD_FDCAN3_FIFO,
                              MR_BOARD_FDCAN3_STD_FILTERS, MR_BOARD_FDCAN3_EXT_FILTERS);
#endif
  return ok;
#else
  return 0;
#endif
}
