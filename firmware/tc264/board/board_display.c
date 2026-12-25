/**
 * @file board_display.c
 * @brief IPS114 两页脱机调试监控（“行走／惯性”双页；仅在上电待机或停车后刷新，严禁阻塞 2/5 ms 闭环）。
 *
 * 硬件适配要点：
 *   - 本板 IPS 背光直接接 3.3 V，初始化必须跳过逐飞通用库对 P15.4 (IPS114_BLK_PIN) 的控制；
 *   - 本车无负压风扇测速线，行走/惯性页仅显示风扇占空比，不显示或虚构风扇实测转速；
 *   - 启用前定义 MYGO_ENABLE_IPS=1。
 */
#include "board.h"

#ifndef MYGO_ENABLE_IPS
#define MYGO_ENABLE_IPS 0
#endif

#if MYGO_ENABLE_IPS
#include <stdio.h>
#include "zf_device_ips114.h"
#include "zf_common_font.h"
#include "zf_driver_delay.h"
#include "zf_driver_gpio.h"
#include "zf_driver_soft_spi.h"
#include "zf_driver_spi.h"

static uint8_t last_page = 0xffu;

#if IPS114_USE_SOFT_SPI
static soft_spi_info_struct display_spi;
#define DISPLAY_WRITE_8(d) soft_spi_write_8bit(&display_spi, (d))
#else
#define DISPLAY_WRITE_8(d) spi_write_8bit(IPS114_SPI, (d))
#endif

static void write_cmd(uint8_t cmd)
{
    IPS114_DC(0);
    DISPLAY_WRITE_8(cmd);
    IPS114_DC(1);
}

/* 独立实现横屏初始化并显式跳过 IPS114_BLK_PIN (P15.4) 的 GPIO 初始化 */
static void ips114_init_no_backlight(void)
{
    static const uint8_t e0[] = {0xD0, 0x04, 0x0D, 0x11, 0x13, 0x2B, 0x3F,
                                 0x54, 0x4C, 0x18, 0x0D, 0x0B, 0x1F, 0x23};
    static const uint8_t e1[] = {0xD0, 0x04, 0x0C, 0x11, 0x13, 0x2C, 0x3F,
                                 0x44, 0x51, 0x2F, 0x1F, 0x1F, 0x20, 0x23};
    static const uint8_t b2[] = {0x0C, 0x0C, 0x00, 0x33, 0x33};

#if IPS114_USE_SOFT_SPI
    soft_spi_init(&display_spi, 0, IPS114_SOFT_SPI_DELAY, IPS114_SCL_PIN,
                  IPS114_SDA_PIN, SOFT_SPI_PIN_NULL, SOFT_SPI_PIN_NULL);
#else
    spi_init(IPS114_SPI, SPI_MODE0, IPS114_SPI_SPEED, IPS114_SCL_PIN,
             IPS114_SDA_PIN, IPS114_SDA_IN_PIN, SPI_CS_NULL);
#endif
    gpio_init(IPS114_DC_PIN, GPO, GPIO_LOW, GPO_PUSH_PULL);
    gpio_init(IPS114_RST_PIN, GPO, GPIO_LOW, GPO_PUSH_PULL);
    gpio_init(IPS114_CS_PIN, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    /* 本板背光直连 3.3 V：此处刻意跳过 IPS114_BLK_PIN (P15.4) 初始化 */

    ips114_set_dir(IPS114_CROSSWISE);
    ips114_set_font(IPS114_8X16_FONT);
    ips114_set_color(RGB565_WHITE, RGB565_BLACK);

    IPS114_RST(0);
    system_delay_ms(5);
    IPS114_RST(1);
    system_delay_ms(120);

    IPS114_CS(0);
    write_cmd(0x11);
    write_cmd(0x36); DISPLAY_WRITE_8(0x00);
    write_cmd(0x3A); DISPLAY_WRITE_8(0x05);
    write_cmd(0xB2); for (unsigned i = 0; i < sizeof(b2); ++i) DISPLAY_WRITE_8(b2[i]);
    write_cmd(0xB7); DISPLAY_WRITE_8(0x35);
    write_cmd(0xBB); DISPLAY_WRITE_8(0x37);
    write_cmd(0xC0); DISPLAY_WRITE_8(0x2C);
    write_cmd(0xC2); DISPLAY_WRITE_8(0x01);
    write_cmd(0xC3); DISPLAY_WRITE_8(0x12);
    write_cmd(0xC4); DISPLAY_WRITE_8(0x20);
    write_cmd(0xC6); DISPLAY_WRITE_8(0x0F);
    write_cmd(0xD0); DISPLAY_WRITE_8(0xA4); DISPLAY_WRITE_8(0xA1);
    write_cmd(0xE0); for (unsigned i = 0; i < sizeof(e0); ++i) DISPLAY_WRITE_8(e0[i]);
    write_cmd(0xE1); for (unsigned i = 0; i < sizeof(e1); ++i) DISPLAY_WRITE_8(e1[i]);
    write_cmd(0x21);
    write_cmd(0x29);
    IPS114_CS(1);

    ips114_clear();
}

static void show_line(uint16_t row, const char *text)
{
    char buf[17];
    snprintf(buf, sizeof(buf), "%-16.16s", text ? text : "");
    ips114_show_string(0, (uint16_t)(row * 16u), buf);
}

static void format_tenth(char *out, size_t n, const char *prefix, int tenths, const char *unit)
{
    int abs_v = tenths < 0 ? -tenths : tenths;
    snprintf(out, n, "%s%c%d.%d%s", prefix, tenths < 0 ? '-' : '+',
             abs_v / 10, abs_v % 10, unit);
}
#endif

void board_display_init(void)
{
#if MYGO_ENABLE_IPS
    ips114_init_no_backlight();
    last_page = 0xffu;
    board_display_status("Checking board", 0u);
#endif
}

void board_display_status(const char *status, unsigned fault)
{
#if MYGO_ENABLE_IPS
    char buf[17];
    last_page = 0xffu;
    show_line(0, "MyGo 40rps TC264");
    show_line(1, status ? status : "");
    snprintf(buf, sizeof(buf), "Fault:%-3u       ", fault);
    show_line(2, buf);
#else
    (void)status;
    (void)fault;
#endif
}

void board_display_monitor(const BoardDisplayTelemetry *t, uint8_t page)
{
#if MYGO_ENABLE_IPS
    if (!t) return;
    uint8_t p = page & 1u;
    if (p != last_page) {
        ips114_clear();
        last_page = p;
    }
    char line[24];
    if (p == 0u) {
        /* 第 0 页：行走监控页（轮速、占空比、风机占空比、电压与控制周期统计） */
        show_line(0, "MyGo DRIVE [1/2]");
        show_line(1, t->status);
        snprintf(line, sizeof(line), "F:%u Ph:%d C:%d", t->fault, t->phase, t->corners);
        show_line(2, line);
        format_tenth(line, sizeof(line), "L:", t->left_mrps / 100, " rps");
        show_line(3, line);
        format_tenth(line, sizeof(line), "R:", t->right_mrps / 100, " rps");
        show_line(4, line);
        snprintf(line, sizeof(line), "PWM:%3d /%3d", t->left_duty, t->right_duty);
        show_line(5, line);
        snprintf(line, sizeof(line), "FanDuty:%3d o/oo", t->fan_duty);
        show_line(6, line);
        snprintf(line, sizeof(line), "Bat:%d.%02d V", t->battery_cv / 100,
                 (t->battery_cv < 0 ? -t->battery_cv : t->battery_cv) % 100);
        show_line(7, line);
        snprintf(line, sizeof(line), "Frm:%lu Gap:%lu",
                 (unsigned long)t->frames, (unsigned long)t->max_gap_ms);
        show_line(8, line);
        snprintf(line, sizeof(line), "Miss:%lu", (unsigned long)t->missed_slots);
        show_line(9, line);
    } else {
        /* 第 1 页：惯性监控页（IMU 就绪、航向、±1000°/s 滤波角速度、零偏与重力 Z 分量） */
        show_line(0, "MyGo INERT [2/2]");
        show_line(1, t->status);
        snprintf(line, sizeof(line), "IMU:%s F:%u", t->imu_ready ? "OK  " : "WAIT", t->fault);
        show_line(2, line);
        format_tenth(line, sizeof(line), "H:", t->heading_mdeg / 100, " d");
        show_line(3, line);
        format_tenth(line, sizeof(line), "Y:", t->yaw_cdps / 10, " dps");
        show_line(4, line);
        format_tenth(line, sizeof(line), "B:", t->gyro_bias_cdps / 10, " dps");
        show_line(5, line);
        snprintf(line, sizeof(line), "Az:%d mg", t->accel_z_mg);
        show_line(6, line);
        snprintf(line, sizeof(line), "Bat:%d.%02d V", t->battery_cv / 100,
                 (t->battery_cv < 0 ? -t->battery_cv : t->battery_cv) % 100);
        show_line(7, line);
        snprintf(line, sizeof(line), "FanDuty:%3d o/oo", t->fan_duty);
        show_line(8, line);
        snprintf(line, sizeof(line), "Ph:%d Cor:%d", t->phase, t->corners);
        show_line(9, line);
    }
#else
    (void)t;
    (void)page;
#endif
}
