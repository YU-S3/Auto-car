/**
 * @file cpu0_main.c
 * @brief CPU0 主核入口：初始化系统时钟、等待双核同步就绪后运行车辆控制应用。
 */
#include "vehicle_app.h"
#include "zf_common_clock.h"

void core0_main(void)
{
    clock_init();
    cpu_wait_event_ready();
    vehicle_app_run();

    for (;;)
    {
        /* 启动框架要求核心入口函数保持永不返回 */
    }
}
