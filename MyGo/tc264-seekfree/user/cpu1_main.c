#include "IfxScuWdt.h"
#include "zf_common_clock.h"
#include "zf_common_interrupt.h"

void core1_main(void)
{
    /* Keep CPU1 interrupt-driven delay disabled so the barrier uses timer polling. */
    interrupt_global_disable();
    IfxScuWdt_disableCpuWatchdog(IfxScuWdt_getCpuWatchdogPassword());
    cpu_wait_event_ready();

    for (;;)
    {
        /* The vehicle application runs on CPU0. */
    }
}
