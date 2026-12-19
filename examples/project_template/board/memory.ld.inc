/* 放在主链接脚本 SECTIONS 内；H723 的 RAM_D2 由 MEMORY 定义。 */
.dma_buffer (NOLOAD) : ALIGN(32)
{
  __dma_buffer_start__ = .;
  KEEP(*(.dma_buffer .dma_buffer.*))
  . = ALIGN(32);
  __dma_buffer_end__ = .;
} >RAM_D2
ASSERT(__dma_buffer_start__ >= 0x30000000 && __dma_buffer_end__ <= 0x30008000,
       "DMA buffers must be in H723 RAM_D2")

/* 只收纳 FreeRTOS 接管的原始栈，不放有构造函数或依赖零初始化的对象。 */
.mr_task_stack (NOLOAD) : ALIGN(8)
{
  __mr_stack_start__ = .;
  *(.mr_task_stack)
  . = ALIGN(8);
  __mr_stack_end__ = .;
} >RAM_D1
ASSERT(__mr_stack_start__ >= 0x24000000 && __mr_stack_end__ <= 0x24050000,
       "Task stacks must be in H723 RAM_D1")
