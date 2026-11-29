#include "vehicle_app.h"
#include "zf_common_clock.h"

void core0_main(void)
{
    clock_init();
    cpu_wait_event_ready();
    vehicle_app_run();

    for (;;)
    {
        /* Core startup requires this entry point to remain active. */
    }
}
