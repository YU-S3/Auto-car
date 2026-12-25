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

#if MYGO_DUAL_CORE
#define MYGO_CAMERA_VECTOR_TABLE 1
#else
#define MYGO_CAMERA_VECTOR_TABLE 0
#endif

/* 双核模式下相机 DMA 中断与图像解包均由 CPU1 执行。 */
IFX_INTERRUPT(camera_marker_isr, MYGO_CAMERA_VECTOR_TABLE, DMA_INT_PRIO)
{
    board_camera_marker_isr();
}

#if MYGO_CAMERA_CONTINUOUS
IFX_INTERRUPT(camera_block_isr, MYGO_CAMERA_VECTOR_TABLE, MYGO_CAMERA_BLOCK_INT_PRIO)
{
    board_camera_block_isr();
}
#endif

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
