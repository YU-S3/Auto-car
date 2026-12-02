/**
 * @file board_io.c
 * @brief 板级基础传感与 IO 驱动：STM0 毫秒时钟、S3 按键、GPT120 双轮编码器、VADC 电压与 IMU660RB。
 *
 * 硬件映射（均按实车标定保留）：
 *   - 左轮编码器：GPT120 T4，计数 P02.8、方向 P00.9（取反使前进为正）
 *   - 右轮编码器：GPT120 T6，计数 P20.3、方向 P20.0
 *   - 电池电压：VADC G0 AN11 背景连续扫描，换算 0..4095 -> 0..3630 cV
 *   - IMU660RB：QSPI0 (P20.11~P20.14)，104 Hz、±2 g、±1000 °/s
 *   - 发车/急停按键 S3：P20.7（上拉输入，低电平有效）
 */
#include "board.h"

#include "IfxCpu.h"
#include "IfxGpt12.h"
#include "IfxPort.h"
#include "IfxPort_reg.h"
#include "IfxScuCcu.h"
#include "IfxStm.h"
#include "IfxVadc.h"
#include "IfxVadc_reg.h"
#include "zf_device_imu660rb.h"
#include "zf_driver_flash.h"
#include "zf_driver_gpio.h"
#include "zf_driver_spi.h"
#include <string.h>

#if IMU660RB_USE_SOFT_IIC
#error MyGo requires the IMU660RB wired to QSPI0
#endif

#ifndef MYGO_IMU_ODR_416HZ
#if defined(MYGO_HIGH_SPEED_MODE) && MYGO_HIGH_SPEED_MODE
#define MYGO_IMU_ODR_416HZ 1
#else
#define MYGO_IMU_ODR_416HZ 0
#endif
#endif

/* ==================== 传感器寄存器与常量 ==================== */
enum {
    START_KEY_PIN = 7,
    IMU_STATUS = 0x1e,
    IMU_DATA_READY = 0x03,
    IMU_ID = 0x6b,
    IMU_CTRL3 = 0x44,       /* 开启 BDU 块数据更新保护与寄存器地址自增 */
    IMU_ACC_CONFIG = MYGO_IMU_ODR_416HZ ? 0x60 : 0x40,  /* 416/104 Hz, ±2 g */
    IMU_GYR_CONFIG = MYGO_IMU_ODR_416HZ ? 0x68 : 0x48   /* 416/104 Hz, ±1000 dps */
};

static uint32_t ticks_per_ms;
static uint16_t position[2];
static bool encoder_ready;
static bool battery_ready;
static bool imu_ready;

/* ==================== 编码器、ADC 与 IMU 初始化 ==================== */

static void init_encoders(void)
{
    IfxGpt12_enableModule(&MODULE_GPT120);
    if (GPT120_CLC.B.DISS != 0u) {
        return;
    }

    /* T4/T6 均配置为 A 引脚上升沿计数、EUD 引脚控制增减方向的原车标定模式 */
    IfxPort_setPinModeInput(&MODULE_P02, 8, IfxPort_InputMode_noPullDevice);
    IfxPort_setPinModeInput(&MODULE_P00, 9, IfxPort_InputMode_noPullDevice);
    IfxPort_setPinModeInput(&MODULE_P20, 3, IfxPort_InputMode_noPullDevice);
    IfxPort_setPinModeInput(&MODULE_P20, 0, IfxPort_InputMode_noPullDevice);
    GPT120_T4CON.U = 0;
    GPT120_T6CON.U = 0;
    GPT120_PISEL.U &= ~0x33c0u;
    GPT120_T4.U = 32768u;
    GPT120_T6.U = 32768u;
    GPT120_T4CON.U = 0x1149u;
    GPT120_T6CON.U = 0x0149u;
    position[0] = (uint16_t)GPT120_T4.U;
    position[1] = (uint16_t)GPT120_T6.U;
    encoder_ready = true;
}

static bool init_battery(void)
{
    uint32_t hz = (uint32_t)IfxScuCcu_getSpbFrequency();
    uint32_t divider = (hz + 19999999u) / 20000000u;
    if (divider == 0u || divider > 32u) {
        return false;
    }

    IfxVadc_enableModule(&MODULE_VADC);
    if (VADC_CLC.B.DISS != 0u) {
        return false;
    }

    /* 配置 G0 AN11 为连续背景自动扫描模式，读取时直接取结果寄存器，无等待阻塞 */
    VADC_GLOBCFG.U = 0x8000u | (divider - 1u);
    VADC_G0_ARBCFG.U = 3u;
    IfxStm_waitTicks(&MODULE_STM0, 2u * ticks_per_ms);
    VADC_GLOBCFG.U |= 1u << 31;
    IfxStm_waitTicks(&MODULE_STM0, 5u * ticks_per_ms);
    VADC_G0_CHCTR11.U = 11u << 16;
    VADC_G0_ARBPR.U = 0x04000100u;
    VADC_BRSSEL0.U = 1u << 11;
    VADC_BRSMR.U = 0x211u;
    return true;
}

static void imu_read(uint8_t reg, uint8_t *data, uint32_t size)
{
    IMU660RB_CS(0);
    spi_read_8bit_registers(IMU660RB_SPI, reg | IMU660RB_SPI_R, data, size);
    IMU660RB_CS(1);
}

static void imu_write(uint8_t reg, uint8_t value)
{
    IMU660RB_CS(0);
    spi_write_8bit_register(IMU660RB_SPI, reg | IMU660RB_SPI_W, value);
    IMU660RB_CS(1);
}

static bool init_imu(void)
{
    uint8_t id = 0;
    uint8_t config[3] = {0};
    if (imu660rb_init() != 0u) {
        return false;
    }

    imu_write(IMU660RB_CTRL3_C, IMU_CTRL3);
    imu_write(IMU660RB_CTRL1_XL, IMU_ACC_CONFIG);
    imu_write(IMU660RB_CTRL2_G, IMU_GYR_CONFIG);
    imu_read(IMU660RB_WHO_AM_I, &id, 1u);
    imu_read(IMU660RB_CTRL1_XL, config, sizeof(config));
    return id == IMU_ID && config[0] == IMU_ACC_CONFIG
        && config[1] == IMU_GYR_CONFIG && config[2] == IMU_CTRL3;
}

bool board_io_init(void)
{
    float frequency = IfxStm_getFrequency(&MODULE_STM0);
    if (!(frequency >= 10000000.0f && frequency <= 200000000.0f)) {
        return false;
    }
    ticks_per_ms = (uint32_t)frequency / 1000u;
    IfxPort_setPinModeInput(&MODULE_P20, START_KEY_PIN, IfxPort_InputMode_pullUp);
    init_encoders();
    battery_ready = init_battery();
    imu_ready = init_imu();
    return encoder_ready && battery_ready && imu_ready;
}

/* ==================== 实时采样读取接口 ==================== */

uint32_t board_now_ms(void)
{
    uint32_t hi1, lo, hi2;
    uint64_t ticks;
    if (ticks_per_ms == 0u) {
        return 0u;
    }
    /* 无锁双读 STM0 TIM6(高 32 位)/TIM0(低 32 位)，避免 CPU0/CPU1 并发争用 STM0.CAP 锁存寄存器 */
    do {
        hi1 = MODULE_STM0.TIM6.U;
        lo  = MODULE_STM0.TIM0.U;
        hi2 = MODULE_STM0.TIM6.U;
    } while (hi1 != hi2);
    ticks = (((uint64_t)hi1) << 32) | (uint64_t)lo;
    return (uint32_t)(ticks / ticks_per_ms);
}

bool board_key_pressed(void)
{
    return !IfxPort_getPinState(&MODULE_P20, START_KEY_PIN);
}

int board_battery_cv(void)
{
    uint32_t raw;
    if (!battery_ready) {
        return 0;
    }
    raw = VADC_G0_RESD11.U;
    if ((raw & 0x81f00000u) != 0x80b00000u) {
        return 0;
    }
    return (int)(((raw & 4095u) * 3630u + 2047u) / 4095u);
}

/* 有符号 16 位回卷差值换算 */
static int encoder_displacement(uint16_t current, uint16_t previous)
{
    uint16_t difference = (uint16_t)(current - previous);
    return difference < 32768u ? (int)difference : (int)difference - 65536;
}

void board_encoder_delta(int delta[2])
{
    uint16_t left;
    uint16_t right;
    if (!encoder_ready) {
        delta[0] = 0;
        delta[1] = 0;
        return;
    }
    left = (uint16_t)GPT120_T4.U;
    right = (uint16_t)GPT120_T6.U;
    delta[0] = -encoder_displacement(left, position[0]);
    delta[1] = encoder_displacement(right, position[1]);
    position[0] = left;
    position[1] = right;
}

bool board_imu_sample(int accel_mg[3], int gyro_cdps[3])
{
    uint8_t status = 0;
    uint8_t raw[12] = {0};
    unsigned i;
    bool nonzero = false;
    bool non_ff = false;
    if (!imu_ready) {
        return false;
    }
    imu_read(IMU_STATUS, &status, 1u);
    if (status == 0xff || (status & IMU_DATA_READY) != IMU_DATA_READY) {
        return false;
    }
    imu_read(IMU660RB_OUTX_L_G, raw, sizeof(raw));
    for (i = 0; i < sizeof(raw); ++i) {
        nonzero |= raw[i] != 0u;
        non_ff |= raw[i] != 0xffu;
    }
    if (!nonzero || !non_ff) {
        return false;
    }
    for (i = 0; i < 3u; ++i) {
        uint16_t gyro = (uint16_t)(raw[2u * i] | (raw[2u * i + 1u] << 8));
        uint16_t accel = (uint16_t)(raw[6u + 2u * i] | (raw[7u + 2u * i] << 8));
        accel_mg[i] = encoder_displacement(accel, 0u) * 61 / 1000;
        gyro_cdps[i] = encoder_displacement(gyro, 0u) * 35 / 10;
    }
    return true;
}

/* ==================== Data Flash 路线持久化 ==================== */
enum {
    ROUTE_FLASH_META_PAGE = 0u,
    ROUTE_FLASH_DATA_PAGE = 1u,
    ROUTE_FLASH_HDR_MAGIC = 0x52544831u, /* "RTH1" */
    ROUTE_FLASH_MAX_WORDS = 512u
};

bool board_flash_load_route(void *buf, uint32_t max_bytes, uint32_t *out_bytes)
{
    uint32_t hdr[2] = {0u, 0u};
    uint32_t words_buf[ROUTE_FLASH_MAX_WORDS];
    if (!buf || !max_bytes) return false;
    if (flash_check(0u, ROUTE_FLASH_META_PAGE) != 1u ||
        flash_check(0u, ROUTE_FLASH_DATA_PAGE) != 1u) {
        return false;
    }
    flash_read_page(0u, ROUTE_FLASH_META_PAGE, hdr, 2u);
    if (hdr[0] != ROUTE_FLASH_HDR_MAGIC || hdr[1] == 0u ||
        hdr[1] > max_bytes || hdr[1] > ROUTE_FLASH_MAX_WORDS * 4u) {
        return false;
    }
    const uint32_t words = (hdr[1] + 3u) / 4u;
    flash_read_page(0u, ROUTE_FLASH_DATA_PAGE, words_buf, (uint16_t)words);
    memcpy(buf, words_buf, hdr[1]);
    if (out_bytes) *out_bytes = hdr[1];
    return true;
}

bool board_flash_save_route(const void *buf, uint32_t bytes)
{
    uint32_t words_buf[ROUTE_FLASH_MAX_WORDS];
    uint32_t verify_buf[ROUTE_FLASH_MAX_WORDS];
    uint32_t hdr[2];
    if (!buf || bytes == 0u || bytes > ROUTE_FLASH_MAX_WORDS * 4u) return false;
    const uint32_t words = (bytes + 3u) / 4u;
    if (words > EEPROM_PAGE_LENGTH) return false;

    memset(words_buf, 0, words * 4u);
    memcpy(words_buf, buf, bytes);
    hdr[0] = ROUTE_FLASH_HDR_MAGIC;
    hdr[1] = bytes;

    flash_erase_page(0u, ROUTE_FLASH_DATA_PAGE);
    flash_write_page(0u, ROUTE_FLASH_DATA_PAGE, words_buf, (uint16_t)words);
    flash_erase_page(0u, ROUTE_FLASH_META_PAGE);
    flash_write_page(0u, ROUTE_FLASH_META_PAGE, hdr, 2u);

    flash_read_page(0u, ROUTE_FLASH_DATA_PAGE, verify_buf, (uint16_t)words);
    return memcmp(words_buf, verify_buf, words * 4u) == 0;
}
