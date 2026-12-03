/**
 * @file cpu0_main.c
 * @brief CPU0 主核入口：先将驱动引脚拉低，再初始化时钟、等待双核同步并运行车辆控制应用。
 */
#include "board.h"
#include "vehicle_app.h"
#include "zf_common_clock.h"

void core0_main(void)
{
    board_drive_safe_pins_init();
    clock_init();
    cpu_wait_event_ready();
    vehicle_app_run();

    for (;;)
    {
        /* 启动框架要求核心入口函数保持永不返回 */
    }
}
