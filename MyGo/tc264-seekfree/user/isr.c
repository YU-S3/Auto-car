/**
 * @file isr.c
 * @brief 外设中断向量接线：支持按 MYGO_DUAL_CORE 将相机 DMA4 场标记中断路由至 CPU1（或单核 CPU0）。
 */
#include "../app/ipc_mailbox.h"
#include "../board/board_camera_config.h"
#include "IfxCpu_Irq.h"
#include "isr_config.h"
#include "zf_common_debug.h"
#include "zf_driver_uart.h"

/* 相机 VSYNC 触发的 DMA 通道 4 完成/标记中断：双核模式下交由 CPU1 响应，零抢占 CPU0 实时控制环 */
#if MYGO_DUAL_CORE
IFX_INTERRUPT(camera_marker_isr, 1, DMA_INT_PRIO)
#else
IFX_INTERRUPT(camera_marker_isr, 0, DMA_INT_PRIO)
#endif
{
    board_camera_marker_isr();
}

IFX_INTERRUPT(uart0_tx_isr, 0, UART0_TX_INT_PRIO)
{
    /* 逐飞调试串口默认采用轮询方式发送，此处保留空向量占位 */
}

IFX_INTERRUPT(uart0_rx_isr, 0, UART0_RX_INT_PRIO)
{
#if DEBUG_UART_USE_INTERRUPT
    debug_interrupr_handler();
#endif
}

IFX_INTERRUPT(uart0_er_isr, 0, UART0_ER_INT_PRIO)
{
    IfxAsclin_Asc_isrError(&uart0_handle);
}
