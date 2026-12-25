/**
 * @file cpu1_main.c
 * @brief CPU1 从核入口：双核模式下激活全局中断并独占运行相机 DMA 解包与视觉计算流水线。
 */
#include "../app/ipc_mailbox.h"
#include "../app/vehicle_app.h"
#include "IfxScuWdt.h"
#include "zf_common_clock.h"
#include "zf_common_interrupt.h"

void core1_main(void)
{
    interrupt_global_disable();
    IfxScuWdt_disableCpuWatchdog(IfxScuWdt_getCpuWatchdogPassword());
    cpu_wait_event_ready();

#if MYGO_DUAL_CORE
    interrupt_global_enable(0);
    vehicle_vision_run();
#endif

    for (;;)
    {
        /* 启动框架要求核心入口函数保持永不返回 */
    }
}
