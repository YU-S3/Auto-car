#include "../board/board_camera_config.h"
#include "IfxCpu_Irq.h"
#include "isr_config.h"
#include "zf_common_debug.h"
#include "zf_driver_uart.h"

IFX_INTERRUPT(camera_marker_isr, 0, DMA_INT_PRIO)
{
    board_camera_marker_isr();
}

IFX_INTERRUPT(uart0_tx_isr, 0, UART0_TX_INT_PRIO)
{
    /* The Seekfree UART transmits by polling. */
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
