/**
 * @file board_camera.c
 * @brief MT9V034 裸传感器 SCCB 配置、ERU/DMA 双通道无阻塞采图与双场行解包。
 *
 * 硬件映射（沿用实车接线，不走逐飞 packed 模块驱动）：
 *   - SCCB：SDA P32.4 / SCL P33.13（软件模拟，写模式寄存器 13 = 0x030a 保留行消隐字节）
 *   - 并口像素：P00.0..P00.7 -> PCLK (P14.3 下降沿 -> ERU OGU1 -> DMA5 写入 48 kB CPU1 DSPR)
 *   - 场同步：FRAME_VALID (P33.7 上升沿 -> ERU OGU0 -> DMA4 锁存 DMA5 写指针)
 */
#include "board.h"
#include "board_camera_config.h"
#include "../app/ipc_mailbox.h"

#include "IfxCpu.h"
#include "IfxDma.h"
#include "IfxPort_reg.h"
#include "IfxScu_reg.h"
#include "IfxSrc.h"
#include "isr_config.h"
#include "zf_driver_delay.h"
#include "zf_driver_gpio.h"

#include <string.h>

/* Fixed exposure for the bright blue track, context A. */
#ifndef MYGO_CAM_AEC_AGC
#define MYGO_CAM_AEC_AGC 0
#endif
#ifndef MYGO_CAM_GAIN
#define MYGO_CAM_GAIN 32
#endif
#ifndef MYGO_CAM_EXP_LINES
#define MYGO_CAM_EXP_LINES 115
#endif

#define CAMERA_SDA P32_4
#define CAMERA_SCL P33_13
#define CAMERA_VSYNC_SRC SRC_SCU_SCU_ERU0
#define CAMERA_PCLK_SRC  SRC_SCU_SCU_ERU1
#define CAMERA_VSYNC_DMA IfxDma_ChannelId_4
#define CAMERA_PCLK_DMA  IfxDma_ChannelId_5

/* ==================== DMA 缓冲规格与寄存器常量 ==================== */
enum {
    SENSOR_AEC_AGC = 0xaf,
    SENSOR_ANALOG_GAIN = 0x35,
    SENSOR_SHUTTER_LINES = 0x0b,
    SENSOR_WRITE = 0xb8,
    SENSOR_READ = 0xb9,
    SENSOR_READ_MODE = 13,       /* MT9V034 读出模式寄存器（0x030a 为实车核定格式） */
    RAW_BLOCK_BYTES = 16000,     /* 单条 DMA 链表块长度：3 × 16000 = 48000 B */
    RAW_BLOCKS = 3,
    RAW_BYTES = RAW_BLOCK_BYTES * RAW_BLOCKS,
    MARKERS = 4,                 /* 批采最多保存 4 个边界；连续模式只需最近 2 个。 */
    MARKER_CAPACITY = 16,
    MARKER_RING_BYTES = MARKER_CAPACITY * sizeof(uint32_t),
    CAPTURE_TIMEOUT_MS = 100,
    DMA_WRITE_GUARD_BYTES = 8,   /* DMA5 每个 PCLK 单字节传输，保留额外写入余量。 */
    DMA_SHUTDOWN = (1u << 17) | (1u << 18) | 1u,
    DMA_ENABLE = 1u << 16,
    DMA_CLEAR_LOST = 1u << 18,
    DMA_CLEAR_FLAGS = (1u << 26) | (1u << 25),
    DMA_SIGNAL_BLOCK = 1u << 27,
    DMA_INCREMENT = (1u << 20) | 0x88u,
    DMA_LINKED_LIST = (uint32_t)IfxDma_ChannelShadow_linkedList << 16,
    DMA_CONTINUOUS = 1u << 20
};

#define DMA_HIGH_PRIORITY (2u << 30)
#define CAMERA_MARKER_IRQ SRC_DMA_DMA0_CH4
#define CAMERA_BLOCK_IRQ SRC_DMA_DMA0_CH5
#define CAMERA_TOS (MYGO_DUAL_CORE ? IfxSrc_Tos_cpu1 : IfxSrc_Tos_cpu0)

/* DMA 缓冲经 CPU1 DSPR 的全局总线地址访问。描述符每项 32 B，DMA4 的
 * 64 B 地址环必须按自身长度对齐。 */
#pragma section all "cpu1_dsram"
IFX_ALIGN(8) static volatile uint64_t raw_words[RAW_BYTES / sizeof(uint64_t)];
IFX_ALIGN(32) static Ifx_DMA_CH descriptors[RAW_BLOCKS];
IFX_ALIGN(64) static volatile uint32_t marker_addresses[MARKER_CAPACITY];
#pragma section all restore

_Static_assert(sizeof(Ifx_DMA_CH) == 32, "DMA linked descriptor size");
_Static_assert(MARKER_RING_BYTES == 64, "DMA4 circular address length");
_Static_assert(RAW_BLOCK_BYTES < (1u << 14), "DMA5 reload count");

typedef struct {
    uint32_t sequence;
    uint32_t ms;
    uint32_t offset;
#if MYGO_CAMERA_CONTINUOUS
    uint32_t position;
#endif
} CameraBoundary;

static enum { CAMERA_OFF, CAMERA_CAPTURING, CAMERA_RESETTING } volatile camera_state;
static volatile CameraBoundary boundaries[MARKERS];
static volatile unsigned boundary_count;
static volatile bool marker_running;
static uint32_t sensor_sequence;
static unsigned marker_head;
static volatile uint32_t last_boundary_ms;
static uint32_t capture_started_ms;

/* 供 ADS 台架读取，所有计数写入均由采图核负责。 */
static volatile struct {
    uint32_t vsync_edges;
    uint32_t marker_discontinuities;
    uint32_t pixel_request_losses;
    uint32_t overwritten_fields;
    uint32_t decode_rejections;
    uint32_t decoded_fields;
    uint32_t last_unpack_ms;
} camera_stats;

#if MYGO_CAMERA_CONTINUOUS
static volatile unsigned pixel_block;
static volatile uint32_t pixel_block_position;
static volatile uint32_t previous_marker_position;
static uint32_t last_attempted_sequence;
#endif

/* ==================== 软件 SCCB 时序与传感器寄存器读写 ==================== */

static void sccb_pin(gpio_pin_enum pin, bool high)
{
    gpio_set_level(pin, high);
    system_delay_us(5);
}

static void sccb_start(void)
{
    sccb_pin(CAMERA_SDA, true);
    sccb_pin(CAMERA_SCL, true);
    sccb_pin(CAMERA_SDA, false);
    sccb_pin(CAMERA_SCL, false);
}

static void sccb_stop(void)
{
    sccb_pin(CAMERA_SDA, false);
    sccb_pin(CAMERA_SCL, true);
    sccb_pin(CAMERA_SDA, true);
}

static bool sccb_send(uint8_t byte)
{
    for (unsigned bit = 0x80u; bit != 0; bit >>= 1) {
        sccb_pin(CAMERA_SDA, (byte & bit) != 0);
        sccb_pin(CAMERA_SCL, true);
        sccb_pin(CAMERA_SCL, false);
    }
    sccb_pin(CAMERA_SDA, true);
    sccb_pin(CAMERA_SCL, true);
    bool acknowledged = !gpio_get_level(CAMERA_SDA);
    sccb_pin(CAMERA_SCL, false);
    return acknowledged;
}

static uint8_t sccb_receive(bool acknowledge)
{
    uint8_t byte = 0;
    sccb_pin(CAMERA_SDA, true);
    for (unsigned bit = 0; bit < 8; ++bit) {
        sccb_pin(CAMERA_SCL, true);
        byte = (uint8_t)((byte << 1) | gpio_get_level(CAMERA_SDA));
        sccb_pin(CAMERA_SCL, false);
    }
    sccb_pin(CAMERA_SDA, !acknowledge);
    sccb_pin(CAMERA_SCL, true);
    sccb_pin(CAMERA_SCL, false);
    sccb_pin(CAMERA_SDA, true);
    return byte;
}

static int sensor_read(uint8_t reg)
{
    sccb_start();
    if (!sccb_send(SENSOR_WRITE) || !sccb_send(reg)) {
        sccb_stop();
        return -1;
    }
    sccb_start();
    if (!sccb_send(SENSOR_READ)) {
        sccb_stop();
        return -1;
    }
    unsigned high = sccb_receive(true);
    unsigned low = sccb_receive(false);
    sccb_stop();
    return (int)((high << 8) | low);
}

static bool sensor_write(uint8_t reg, uint16_t value)
{
    sccb_start();
    bool ok = sccb_send(SENSOR_WRITE) && sccb_send(reg) &&
              sccb_send((uint8_t)(value >> 8)) && sccb_send((uint8_t)value);
    sccb_stop();
    return ok;
}

static bool sensor_write_checked(uint8_t reg, uint16_t value)
{
    if (!sensor_write(reg, value)) return false;
    /* Allow a frame boundary for latched settings. */
    for (unsigned attempt = 0; attempt < 12; ++attempt) {
        if (sensor_read(reg) == value) return true;
        system_delay_ms(2);
    }
    return false;
}

/* ==================== DMA 采集启停与 VSYNC 边沿中断 ==================== */

static uint32_t dma_address(const volatile void *address)
{
    return IFXCPU_GLB_ADDR_DSPR(IfxCpu_getCoreId(), (uint32_t)(uintptr_t)address);
}

static void stop_pixels(void)
{
    IfxSrc_disable(&CAMERA_PCLK_SRC);
#if MYGO_CAMERA_CONTINUOUS
    IfxSrc_disable(&CAMERA_BLOCK_IRQ);
#endif
    DMA_TSR5.U = DMA_SHUTDOWN;
    camera_state = CAMERA_RESETTING;
}

static void stop_markers(void)
{
    IfxSrc_disable(&CAMERA_VSYNC_SRC);
    IfxSrc_disable(&CAMERA_MARKER_IRQ);
    DMA_TSR4.U = DMA_SHUTDOWN;
    marker_running = false;
}

static void start_markers(void)
{
    volatile Ifx_DMA_CH *channel = &MODULE_DMA.CH[CAMERA_VSYNC_DMA];
    const volatile Ifx_DMA_CH *pixels = &MODULE_DMA.CH[CAMERA_PCLK_DMA];
    channel->SADR.U = (uint32_t)(uintptr_t)&pixels->DADR;
    channel->DADR.U = dma_address(marker_addresses);
    channel->ADICR.U = DMA_INCREMENT | (1u << 21) |
        ((uint32_t)IfxDma_ChannelIncrementCircular_64 << 12) |
        ((2u | (uint32_t)IfxDma_ChannelInterruptControl_transferCountDecremented) << 26);
    channel->CHCFGR.U = DMA_HIGH_PRIORITY | DMA_CONTINUOUS | (2u << 21) | MARKER_CAPACITY;
    channel->CHCSR.U = DMA_CLEAR_FLAGS;
    marker_head = 0;
    marker_running = true;
    __dsync();
    CAMERA_MARKER_IRQ.B.IOVCLR = 1;
    IfxSrc_clearRequest(&CAMERA_MARKER_IRQ);
    IfxSrc_enable(&CAMERA_MARKER_IRQ);
    DMA_TSR4.U = DMA_ENABLE;
    SCU_FMR.U = 1u << (16 + 4);
    CAMERA_VSYNC_SRC.U = 0x1c04u | (1u << 25) | (1u << 28);
}

static void start_pixels(void)
{
    uint32_t raw = dma_address(raw_words);
    volatile Ifx_DMA_CH *pixels = &MODULE_DMA.CH[CAMERA_PCLK_DMA];

    for (unsigned i = 0; i < RAW_BLOCKS; ++i) {
        bool has_next = MYGO_CAMERA_CONTINUOUS || i + 1 < RAW_BLOCKS;
        Ifx_DMA_CH *desc = &descriptors[i];
        desc->RDCRCR.U = 0;
        desc->SDCRCR.U = 0;
        desc->SADR.U = (uint32_t)(uintptr_t)&P00_IN;
        desc->DADR.U = raw + i * RAW_BLOCK_BYTES;
        desc->ADICR.U = DMA_INCREMENT | (has_next ? DMA_LINKED_LIST : 0);
        desc->CHCFGR.U = DMA_HIGH_PRIORITY | RAW_BLOCK_BYTES |
                         (has_next ? DMA_CONTINUOUS : 0);
        desc->SHADR.U = has_next ? dma_address(&descriptors[(i + 1) % RAW_BLOCKS]) : 0;
        /* 置位 SIT 以在每次新描述符装入时产生块中断，保持 SCH=0 确保仅由 PCLK 搬运像素 */
        desc->CHCSR.U = MYGO_CAMERA_CONTINUOUS ? DMA_SIGNAL_BLOCK : 0;
    }
    __dsync();
    pixels->RDCRCR.U = descriptors[0].RDCRCR.U;
    pixels->SDCRCR.U = descriptors[0].SDCRCR.U;
    pixels->SADR.U = descriptors[0].SADR.U;
    pixels->DADR.U = descriptors[0].DADR.U;
    pixels->ADICR.U = descriptors[0].ADICR.U;
    pixels->CHCFGR.U = descriptors[0].CHCFGR.U;
    pixels->SHADR.U = descriptors[0].SHADR.U;
    pixels->CHCSR.U = DMA_CLEAR_FLAGS;

    boundary_count = 0;
    capture_started_ms = board_now_ms();
#if MYGO_CAMERA_CONTINUOUS
    pixel_block = 0;
    pixel_block_position = 0;
    previous_marker_position = 0;
    last_boundary_ms = capture_started_ms;
    CAMERA_BLOCK_IRQ.B.IOVCLR = 1;
    IfxSrc_clearRequest(&CAMERA_BLOCK_IRQ);
    IfxSrc_enable(&CAMERA_BLOCK_IRQ);
#endif
    camera_state = CAMERA_CAPTURING;
    __dsync();
    DMA_TSR5.U = DMA_ENABLE;
    SCU_FMR.U = 1u << (16 + 1);
    CAMERA_PCLK_SRC.U = 0x1c05u | (1u << 25) | (1u << 28);
}

#if MYGO_CAMERA_CONTINUOUS
void board_camera_block_isr(void)
{
    MODULE_DMA.CH[CAMERA_PCLK_DMA].CHCSR.U = DMA_CLEAR_FLAGS;
    if (camera_state != CAMERA_CAPTURING) {
        return;
    }
    if (CAMERA_BLOCK_IRQ.B.IOV || DMA_TSR5.B.TRL || CAMERA_PCLK_SRC.B.IOV) {
        ++camera_stats.pixel_request_losses;
        stop_pixels();
        return;
    }
    unsigned next = (pixel_block + 1) % RAW_BLOCKS;
    const volatile Ifx_DMA_CH *pixels = &MODULE_DMA.CH[CAMERA_PCLK_DMA];
    if (pixels->SHADR.U != dma_address(&descriptors[(next + 1) % RAW_BLOCKS])) {
        ++camera_stats.pixel_request_losses;
        stop_pixels();
        return;
    }
    pixel_block = next;
    pixel_block_position += RAW_BLOCK_BYTES;
}

/* 在屏蔽相机核中断条件下读取当前像素写入位置；若描述符正切换或中断挂起则拒绝，确保地址属于当前块周期 */
static bool pixel_writer(uint32_t *position, uint32_t *offset)
{
    const volatile Ifx_DMA_CH *pixels = &MODULE_DMA.CH[CAMERA_PCLK_DMA];
    if (camera_state != CAMERA_CAPTURING || !DMA_TSR5.B.HTRE ||
        CAMERA_BLOCK_IRQ.B.SRR || pixels->CHCSR.B.ICH ||
        pixels->SHADR.U != dma_address(&descriptors[(pixel_block + 1) % RAW_BLOCKS])) {
        return false;
    }
    uint32_t next = pixels->DADR.U - dma_address(raw_words);
    uint32_t relative = next - pixel_block * RAW_BLOCK_BYTES;
    if (relative >= RAW_BLOCK_BYTES || DMA_TSR5.B.TRL || CAMERA_PCLK_SRC.B.IOV ||
        CAMERA_BLOCK_IRQ.B.SRR || CAMERA_BLOCK_IRQ.B.IOV || pixels->CHCSR.B.ICH ||
        pixels->SHADR.U != dma_address(&descriptors[(pixel_block + 1) % RAW_BLOCKS])) {
        return false;
    }
    *offset = next;
    *position = pixel_block_position + relative;
    return true;
}
#endif

void board_camera_marker_isr(void)
{
    const volatile Ifx_DMA_CH *channel = &MODULE_DMA.CH[CAMERA_VSYNC_DMA];
    MODULE_DMA.CH[CAMERA_VSYNC_DMA].CHCSR.U = DMA_CLEAR_FLAGS;
    if (!marker_running) {
        return;
    }
    uint32_t offset = channel->DADR.U - dma_address(marker_addresses);
    if (offset >= MARKER_RING_BYTES || offset % sizeof(uint32_t) != 0) {
        ++camera_stats.marker_discontinuities;
        ++sensor_sequence;
        stop_markers();
        stop_pixels();
        return;
    }
    unsigned head = offset / sizeof(uint32_t);
    unsigned pending = (head - marker_head) & (MARKER_CAPACITY - 1);
    unsigned index = marker_head;
    marker_head = head;
    bool lost_edge = DMA_TSR4.B.TRL || CAMERA_VSYNC_SRC.B.IOV;
    bool coalesced = CAMERA_MARKER_IRQ.B.IOV;
    if (lost_edge || coalesced) {
        CAMERA_VSYNC_SRC.B.IOVCLR = 1;
        CAMERA_MARKER_IRQ.B.IOVCLR = 1;
        DMA_TSR4.U = DMA_CLEAR_LOST;
    }
    if (pending == 0 && !lost_edge && !coalesced) {
        return;
    }
    camera_stats.vsync_edges += pending;
    sensor_sequence += pending;
    if (lost_edge || (pending == 0 && coalesced)) {
        /* 硬件丢失边沿的次数未知，预留帧序号间隔并重新同步场序列 */
        ++sensor_sequence;
    }
    uint32_t now = board_now_ms();
    last_boundary_ms = now;
    if (lost_edge || coalesced || pending != 1) {
        ++camera_stats.marker_discontinuities;
        if (camera_state == CAMERA_CAPTURING) {
            stop_pixels();
        }
        return;
    }
    if (camera_state != CAMERA_CAPTURING) {
        return; /* 批采像素已暂停期间，DMA4 仍保持统计传感器场同步沿 */
    }
    if (DMA_TSR5.B.TRL) {
        ++camera_stats.pixel_request_losses;
        stop_pixels();
        return;
    }
    __dsync();
    uint32_t raw_offset = marker_addresses[index] - dma_address(raw_words);
    if (raw_offset >= RAW_BYTES) {
        if (boundary_count != 0) {
            ++camera_stats.marker_discontinuities;
            stop_pixels();
        }
        return;
    }
    CameraBoundary boundary = { .sequence = sensor_sequence, .ms = now, .offset = raw_offset };
#if MYGO_CAMERA_CONTINUOUS
    uint32_t writing;
    uint32_t write_offset;
    bool irqs = IfxCpu_disableInterrupts();
    bool writer_ok = pixel_writer(&writing, &write_offset);
    IfxCpu_restoreInterrupts(irqs);
    if (!writer_ok) {
        ++camera_stats.marker_discontinuities;
        boundary_count = 0;
        return;
    }
    uint32_t since_previous = writing - previous_marker_position;
    previous_marker_position = writing;
    uint32_t since_edge = write_offset >= raw_offset ? write_offset - raw_offset :
                          write_offset + RAW_BYTES - raw_offset;
    if (since_previous >= RAW_BYTES || since_edge > since_previous) {
        ++camera_stats.marker_discontinuities;
        boundary_count = 0;
        return;
    }
    boundary.position = writing - since_edge;
    if (boundary_count == 0 && boundary.position == 0) {
        return; /* 首个 VSYNC 沿可能早于像素 DMA5 使能到达 */
    }
    if (boundary_count != 0) {
        boundaries[0] = boundaries[1];
    }
    boundaries[1] = boundary;
    boundary_count = boundary_count != 0 ? 2 : 1;
#else
    boundaries[boundary_count] = boundary;
    if (++boundary_count == MARKERS) {
        stop_pixels();
    }
#endif
}

/* ==================== 行消隐定界解包与双场提取 ==================== */

static inline uint8_t raw_byte(uint32_t offset)
{
#if MYGO_CAMERA_CONTINUOUS
    if (offset >= RAW_BYTES) {
        offset -= RAW_BYTES;
    }
#endif
    return ((const volatile uint8_t *)raw_words)[offset];
}

/* 先验证所有行，再写出翻转后的 96×120 图像。连续模式可跨原始环尾。 */
static bool unpack_frame(uint32_t start, uint32_t length, uint8_t *frame)
{
    uint32_t end = start + length;
    uint32_t p = start;
    int nominal = (int)((length + BOARD_FRAME_HEIGHT / 2) / BOARD_FRAME_HEIGHT);
    uint16_t offsets[BOARD_FRAME_HEIGHT];
    uint8_t widths[BOARD_FRAME_HEIGHT];
    if (nominal < 64 || nominal > 192) {
        return false;
    }
    for (unsigned row = 0; row < BOARD_FRAME_HEIGHT; ++row) {
        int best = 0;
        int cost = 999;
        for (int n = nominal - 6; n <= nominal + 4; ++n) {
            if (end - p > (unsigned)n && raw_byte(p + n) == 0 && raw_byte(p + n - 1) != 0) {
                int distance = n + 1 - nominal;
                if (distance < 0) {
                    distance = -distance;
                }
                if (distance < cost) {
                    best = n;
                    cost = distance;
                }
            }
        }
        /* 个别拉长行只接受唯一合理的非零到零分隔，且全场须严格为 120 行。 */
        if (best == 0) {
            for (int n = nominal + 5; n <= nominal + 8 && end - p > (unsigned)n; ++n) {
                if (raw_byte(p + n) == 0 && raw_byte(p + n - 1) != 0) {
                    if (best != 0) {
                        return false;
                    }
                    best = n;
                }
            }
        }
        if (best == 0) {
            return false;
        }
        offsets[row] = (uint16_t)(p - start);
        widths[row] = (uint8_t)best;
        p += best;
        while (p < end && raw_byte(p) == 0) {
            ++p;
        }
    }
    if (p != end) {
        return false;
    }
    /* 0x030a 复现实车标定模式，同时对行、列取反。 */
    for (unsigned row = 0; row < BOARD_FRAME_HEIGHT; ++row) {
        p = start + offsets[row];
        unsigned width = widths[row];
        unsigned right = (BOARD_FRAME_HEIGHT - row) * BOARD_FRAME_WIDTH - 1;
        for (unsigned x = 0; x < BOARD_FRAME_WIDTH; ++x) {
            frame[right - x] = raw_byte(p + (x * width + width / 2) / BOARD_FRAME_WIDTH);
        }
    }
    return true;
}

bool board_camera_init(void)
{
    gpio_set_level(CAMERA_SDA, GPIO_HIGH);
    gpio_set_level(CAMERA_SCL, GPIO_HIGH);
    gpio_init(CAMERA_SDA, GPO, GPIO_HIGH, GPO_OPEN_DTAIN);
    gpio_init(CAMERA_SCL, GPO, GPIO_HIGH, GPO_OPEN_DTAIN);
    system_delay_ms(200);
    if (sensor_read(0) != 0x1324 || sensor_read(3) != 480 || sensor_read(4) != 752) {
        return false;
    }
    int mode = sensor_read(SENSOR_READ_MODE);
    if ((mode != 0x0300 && mode != 0x030a) ||
        !sensor_write(SENSOR_READ_MODE, 0x030a) || sensor_read(SENSOR_READ_MODE) != 0x030a) {
        return false;
    }
    if (!sensor_write_checked(SENSOR_AEC_AGC, MYGO_CAM_AEC_AGC) ||
        !sensor_write_checked(SENSOR_ANALOG_GAIN, MYGO_CAM_GAIN) ||
        !sensor_write_checked(SENSOR_SHUTTER_LINES, MYGO_CAM_EXP_LINES)) {
        return false;
    }
    for (unsigned bit = 0; bit < 8; ++bit) {
        gpio_init((gpio_pin_enum)(P00_0 + bit), GPI, GPIO_LOW, GPI_FLOATING_IN);
    }
    gpio_init(P33_7, GPI, GPIO_LOW, GPI_FLOATING_IN);
    gpio_init(P14_3, GPI, GPIO_LOW, GPI_FLOATING_IN);
    stop_markers();
    stop_pixels();
    /* EICR0 高半字配置 P14.3 PCLK 下降沿路由至 OGU1；
     * EICR2 低半字配置 P33.7 FRAME_VALID 上升沿路由至 OGU0。 */
    SCU_EICR0.U = (SCU_EICR0.U & 0xffffu) | (1u << 24) | (1u << 27) | (1u << 28);
    SCU_EICR2.U = (SCU_EICR2.U & 0xffff0000u) | (1u << 9) | (1u << 10) | (1u << 11);
    SCU_IGCR0.U = (1u << 14) | (2u << 30) | (1u << 20);
    IfxSrc_init(&CAMERA_MARKER_IRQ, CAMERA_TOS, DMA_INT_PRIO);
#if MYGO_CAMERA_CONTINUOUS
    IfxSrc_init(&CAMERA_BLOCK_IRQ, CAMERA_TOS, MYGO_CAMERA_BLOCK_INT_PRIO);
#endif
    /* CPU0 完成中断路由配置，由负责相机的目标核自行启动两路 DMA */
    return true;
}

static BoardCameraField field_metadata(CameraBoundary first, CameraBoundary last)
{
    return (BoardCameraField){ .sequence = first.sequence, .start_ms = first.ms, .end_ms = last.ms };
}

static bool capture_timed_out(void)
{
#if MYGO_CAMERA_CONTINUOUS
    uint32_t reference = last_boundary_ms;
#else
    uint32_t reference = capture_started_ms;
#endif
    return board_now_ms() - reference >= CAPTURE_TIMEOUT_MS;
}

#if MYGO_CAMERA_CONTINUOUS
static bool take_latest_field(uint8_t *frame, BoardCameraField fields[2])
{
    if (boundary_count < 2) {
        return false;
    }
    bool interrupts = IfxCpu_disableInterrupts();
    CameraBoundary first = boundaries[0];
    CameraBoundary last = boundaries[1];
    uint32_t position;
    uint32_t unused_offset;
    bool ready = boundary_count == 2 && pixel_writer(&position, &unused_offset);
    IfxCpu_restoreInterrupts(interrupts);
    if (!ready || first.sequence == last_attempted_sequence ||
        last.sequence - first.sequence != 1u) {
        return false;
    }

    uint32_t length = last.position - first.position;
    uint32_t age = position - first.position;
    if (age >= RAW_BYTES - DMA_WRITE_GUARD_BYTES) {
        last_attempted_sequence = first.sequence;
        ++camera_stats.overwritten_fields;
        return false;
    }
    if (length == 0 || length >= RAW_BYTES - DMA_WRITE_GUARD_BYTES) {
        last_attempted_sequence = first.sequence;
        ++camera_stats.decode_rejections;
        return false;
    }
    if (age < length + DMA_WRITE_GUARD_BYTES) {
        return false; /* DMA 写指针尚未安全越过本场末尾字节与保护裕量 */
    }

    uint32_t started = board_now_ms();
    __dsync();
    bool unpacked = unpack_frame(first.offset, length, frame);
    __dsync();
    interrupts = IfxCpu_disableInterrupts();
    ready = pixel_writer(&position, &unused_offset);
    IfxCpu_restoreInterrupts(interrupts);
    last_attempted_sequence = first.sequence;
    if (!ready || position - first.position >= RAW_BYTES - DMA_WRITE_GUARD_BYTES) {
        ++camera_stats.overwritten_fields;
        return false;
    }
    if (!unpacked) {
        ++camera_stats.decode_rejections;
        return false;
    }

    fields[0] = field_metadata(first, last);
    ++camera_stats.decoded_fields;
    camera_stats.last_unpack_ms = board_now_ms() - started;
    return true;
}
#else
static bool decode_batch_interval(unsigned index, uint8_t *out, BoardCameraField *field)
{
    CameraBoundary first = boundaries[index];
    CameraBoundary last = boundaries[index + 1];
    if (first.offset == 0 || first.offset >= last.offset ||
        last.sequence - first.sequence != 1u ||
        !unpack_frame(first.offset, last.offset - first.offset, out)) {
        ++camera_stats.decode_rejections;
        return false;
    }
    *field = field_metadata(first, last);
    ++camera_stats.decoded_fields;
    return true;
}

static bool take_batch(uint8_t *frame, uint8_t *next, bool *has_next, BoardCameraField fields[2])
{
    if (boundary_count < 2) {
        return false;
    }
    uint32_t started = board_now_ms();
    __dsync();
    for (int i = (int)boundary_count - 2; i >= 0; --i) {
        if (i == 0 || next == NULL || has_next == NULL) {
            if (!decode_batch_interval((unsigned)i, frame, &fields[0])) {
                continue;
            }
        } else {
            if (!decode_batch_interval((unsigned)i, next, &fields[1])) {
                continue;
            }
            *has_next = decode_batch_interval((unsigned)i - 1, frame, &fields[0]);
            if (!*has_next) {
                memcpy(frame, next, BOARD_FRAME_BYTES);
                fields[0] = fields[1];
            }
        }
        camera_stats.last_unpack_ms = board_now_ms() - started;
        return true;
    }
    return false;
}
#endif

bool board_camera_take_fields(uint8_t frame[BOARD_FRAME_BYTES],
                              uint8_t next_frame[BOARD_FRAME_BYTES], bool *has_next,
                              BoardCameraField fields[2])
{
    if (has_next != NULL) {
        *has_next = false;
    }
    if (camera_state == CAMERA_CAPTURING && (DMA_TSR5.B.TRL || capture_timed_out())) {
        bool interrupts = IfxCpu_disableInterrupts();
        if (camera_state == CAMERA_CAPTURING && (DMA_TSR5.B.TRL || capture_timed_out())) {
            if (DMA_TSR5.B.TRL) {
                ++camera_stats.pixel_request_losses;
            }
            stop_pixels();
        }
        IfxCpu_restoreInterrupts(interrupts);
    }
    if (camera_state == CAMERA_RESETTING && !DMA_TSR5.B.RST && !DMA_TSR4.B.RST) {
#if MYGO_CAMERA_CONTINUOUS
        bool ready = false;
#else
        bool ready = take_batch(frame, next_frame, has_next, fields);
#endif
        bool interrupts = IfxCpu_disableInterrupts();
        start_pixels();
        if (!marker_running) {
            start_markers();
        }
        IfxCpu_restoreInterrupts(interrupts);
        return ready;
    }
#if MYGO_CAMERA_CONTINUOUS
    (void)next_frame;
    return camera_state == CAMERA_CAPTURING && take_latest_field(frame, fields);
#else
    return false;
#endif
}

bool board_camera_take(uint8_t frame[BOARD_FRAME_BYTES],
                       uint8_t next_frame[BOARD_FRAME_BYTES], bool *has_next,
                       uint32_t *sequence, uint32_t *completed_ms)
{
    BoardCameraField fields[2];
    if (!board_camera_take_fields(frame, next_frame, has_next, fields)) {
        return false;
    }
    BoardCameraField latest = fields[has_next != NULL && *has_next ? 1 : 0];
    *sequence = latest.sequence;
    *completed_ms = latest.end_ms;
    return true;
}
