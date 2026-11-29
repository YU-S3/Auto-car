/**
 * @file cpu1_main.c
 * @brief CPU1 从核入口：关闭全局中断与看门狗后空转待命（CPU1 DSPR 借给相机 DMA 与次场缓冲使用）。
 */
#include "IfxScuWdt.h"
#include "zf_common_clock.h"
#include "zf_common_interrupt.h"

void core1_main(void)
{
    /* 保持 CPU1 全局中断关闭，使多核同步屏障使用定时器轮询 */
    interrupt_global_disable();
    IfxScuWdt_disableCpuWatchdog(IfxScuWdt_getCpuWatchdogPassword());
    cpu_wait_event_ready();

    for (;;)
    {
        /* 整车控制与视觉任务均在 CPU0 上运行 */
    }
}
