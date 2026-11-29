/**
 * @file board_display.c
 * @brief IPS114 屏幕状态显示适配（仅在上电或停车后刷新，避免 SPI 刷屏阻塞轮速闭环）。
 *
 * 启用前须核对 P15.4 背光接线并定义 MYGO_ENABLE_IPS=1。
 */
#include "board.h"

#ifndef MYGO_ENABLE_IPS
#define MYGO_ENABLE_IPS 0
#endif

#if MYGO_ENABLE_IPS
#include "zf_device_ips114.h"
#endif

void board_display_init(void)
{
#if MYGO_ENABLE_IPS
    ips114_set_dir(IPS114_CROSSWISE);
    ips114_init();
    ips114_show_string(0, 0, "MyGo outer lap");
    ips114_show_string(0, 16, "Checking board");
#endif
}

void board_display_status(const char *status, unsigned fault)
{
#if MYGO_ENABLE_IPS
    ips114_show_string(0, 16, status);
    ips114_show_uint(0, 32, fault, 3);
#else
    (void)status;
    (void)fault;
#endif
}
