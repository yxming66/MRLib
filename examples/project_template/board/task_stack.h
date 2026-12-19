#pragma once
// 只用于静态创建的 FreeRTOS 原始栈。链接段见 memory.ld.inc。
#define BOARD_TASK_STACK __attribute__((section(".mr_task_stack"), aligned(8)))
