#include "board.h"

/* Opt in on a bench after confirming P15.4 backlight wiring. Draw only
   while the drive is off so SPI transactions cannot delay wheel control. */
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
