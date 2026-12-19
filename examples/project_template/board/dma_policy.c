#include "board/dma_policy.h"
#include "bsp/dma.h"
#include "main.h"
#include <stddef.h>

// 此 H723 模板仅支持 D-Cache 关闭、DMA1/2 使用 RAM_D2 的方案。
// 符号由链接脚本定义；缺少专用段时让链接失败，避免静默落到 DTCM。
extern unsigned char __dma_buffer_start__[], __dma_buffer_end__[];
static bool Sync(BSP_DMA_Operation_t op, void* buffer, uint16_t bytes, void* ctx) {
  (void)op;
  (void)ctx;
  const uintptr_t p = (uintptr_t)buffer;
  const uintptr_t end = (uintptr_t)__dma_buffer_end__;
  return !(SCB->CCR & SCB_CCR_DC_Msk) && bytes && p >= (uintptr_t)__dma_buffer_start__ &&
         p < end && bytes <= end - p;
}
int Board_ConfigureDma(void) {
  const uintptr_t start = (uintptr_t)__dma_buffer_start__;
  const uintptr_t end = (uintptr_t)__dma_buffer_end__;
  if (start < 0x30000000u || start >= end || end > 0x30008000u ||
      ((start | end) & 31u) || (SCB->CCR & SCB_CCR_DC_Msk)) return 0;
  return BSP_DMA_Configure(Sync, NULL);
}
