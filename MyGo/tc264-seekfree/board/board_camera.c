/**
 * @file board_camera.c
 * @brief MT9V034 裸传感器 SCCB 配置、ERU/DMA 双通道无阻塞采图与双场行解包。
 *
 * 硬件映射（沿用实车接线，不走逐飞 packed 模块驱动）：
 *   - SCCB：SDA P32.4 / SCL P33.13（软件模拟，写模式寄存器 13 = 0x030a 保留行消隐字节）
 *   - 并口像素：P00.0..P00.7 -> PCLK (P14.3 下降沿 -> ERU OGU1 -> DMA5 链表写入 48 KB cpu1_dsram)
 *   - 场同步：VSYNC / FRAME_VALID (P33.7 上升沿 -> ERU OGU0 -> DMA4 抓取 DMA5 当前写指针到 markers[])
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

#define CAMERA_SDA P32_4
#define CAMERA_SCL P33_13
#define CAMERA_VSYNC_SRC SRC_SCU_SCU_ERU0
#define CAMERA_PCLK_SRC  SRC_SCU_SCU_ERU1
#define CAMERA_VSYNC_DMA IfxDma_ChannelId_4
#define CAMERA_PCLK_DMA  IfxDma_ChannelId_5

/* ==================== DMA 缓冲规格与寄存器常量 ==================== */
enum {
    SENSOR_WRITE = 0xb8,
    SENSOR_READ = 0xb9,
    SENSOR_READ_MODE = 13,       /* MT9V034 读出模式寄存器（0x030a 为实车核定格式） */
    RAW_BLOCK_BYTES = 16000,     /* 单条 DMA 链表块长度：3 × 16000 = 48000 B */
    RAW_BLOCKS = 3,
    RAW_BYTES = RAW_BLOCK_BYTES * RAW_BLOCKS,
    MARKERS = 4,                 /* 每次采样最多记录 4 个 VSYNC 边沿（即最多 3 个连续场间隔） */
    MARKER_CAPACITY = 16,
    CAPTURE_TIMEOUT_MS = 100,    /* 单次采集允许的最长等待时间 (ms) */
    DMA_SHUTDOWN = (1u << 17) | (1u << 18) | 1u,
    DMA_ENABLE = 1u << 16,
    DMA_CLEAR_FLAGS = (1u << 26) | (1u << 25),
    DMA_INCREMENT = (1u << 20) | 0x88u,
    DMA_LINKED_LIST = 12u << 16,
    DMA_CONTINUOUS = 1u << 20
};

#define DMA_HIGH_PRIORITY (2u << 30)

/* 借用空闲 CPU1 DSPR 存放 48 KB 原始 DMA 缓冲、3 个 32 B 链表描述符及 16 个场指针标记，
 * 由 CPU0 和两个 DMA 通道通过全局总线地址访问。 */
#pragma section all "cpu1_dsram"
IFX_ALIGN(8) static volatile uint64_t raw_words[RAW_BYTES / sizeof(uint64_t)];
IFX_ALIGN(32) static Ifx_DMA_CH descriptors[RAW_BLOCKS];
IFX_ALIGN(8) static volatile uint32_t markers[MARKER_CAPACITY];
#pragma section all restore

static enum {
    CAMERA_OFF,
    CAMERA_CAPTURING,
    CAMERA_RESETTING
} volatile camera_state;
static uint32_t capture_started_ms;
static uint32_t frame_sequence;
static volatile unsigned marker_count;
static volatile uint32_t marker_ms[MARKERS];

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

/* ==================== DMA 采集启停与 VSYNC 边沿中断 ==================== */

static uint32_t dma_address(const volatile void *address)
{
    return IFXCPU_GLB_ADDR_DSPR(IfxCpu_getCoreId(), (uint32_t)(uintptr_t)address);
}

static void stop_capture(void)
{
    IfxSrc_disable(&CAMERA_VSYNC_SRC);
    IfxSrc_disable(&CAMERA_PCLK_SRC);
    IfxSrc_disable(&SRC_DMA_DMA0_CH4);
    /* 软复位 DMA4/5；前台在读取或复写缓冲区前会等待 RST 位清零 */
    DMA_TSR4.U = DMA_SHUTDOWN;
    DMA_TSR5.U = DMA_SHUTDOWN;
    camera_state = CAMERA_RESETTING;
}

static void start_capture(void)
{
    uint32_t raw = dma_address(raw_words);
    volatile Ifx_DMA_CH *pixels = &MODULE_DMA.CH[CAMERA_PCLK_DMA];
    volatile Ifx_DMA_CH *timestamps = &MODULE_DMA.CH[CAMERA_VSYNC_DMA];

    for (unsigned i = 0; i < RAW_BLOCKS; ++i) {
        bool has_next = i + 1 < RAW_BLOCKS;
        Ifx_DMA_CH *desc = &descriptors[i];
        desc->RDCRCR.U = 0;
        desc->SDCRCR.U = 0;
        desc->SADR.U = (uint32_t)(uintptr_t)&P00_IN;
        desc->DADR.U = raw + i * RAW_BLOCK_BYTES;
        desc->ADICR.U = DMA_INCREMENT | (has_next ? DMA_LINKED_LIST : 0);
        desc->CHCFGR.U = DMA_HIGH_PRIORITY | RAW_BLOCK_BYTES |
                         (has_next ? DMA_CONTINUOUS : 0);
        desc->SHADR.U = has_next ? dma_address(&descriptors[i + 1]) : 0;
        desc->CHCSR.U = 0;
    }
    for (unsigned i = 0; i < MARKER_CAPACITY; ++i) {
        markers[i] = 0;
    }
    pixels->RDCRCR.U = descriptors[0].RDCRCR.U;
    pixels->SDCRCR.U = descriptors[0].SDCRCR.U;
    pixels->SADR.U = descriptors[0].SADR.U;
    pixels->DADR.U = descriptors[0].DADR.U;
    pixels->ADICR.U = descriptors[0].ADICR.U;
    pixels->CHCFGR.U = descriptors[0].CHCFGR.U;
    pixels->SHADR.U = descriptors[0].SHADR.U;
    pixels->CHCSR.U = DMA_CLEAR_FLAGS;

    /* FRAME_VALID 经 ERU0 触发 DMA4：每个场边沿自动锁存 DMA5 当前目的写指针，
     * 写指针精度不受 CPU 中断延迟影响；注意 TC26x 上 DMA4 无影子寄存器。 */
    timestamps->SADR.U = (uint32_t)(uintptr_t)&pixels->DADR;
    timestamps->DADR.U = dma_address(markers);
    timestamps->ADICR.U = DMA_INCREMENT |
        ((2u | (uint32_t)IfxDma_ChannelInterruptControl_transferCountDecremented) << 26);
    timestamps->CHCFGR.U = DMA_HIGH_PRIORITY | (2u << 21) | MARKER_CAPACITY;
    timestamps->CHCSR.U = DMA_CLEAR_FLAGS;

    marker_count = 0;
    capture_started_ms = board_now_ms();
    camera_state = CAMERA_CAPTURING;
    __dsync();
    IfxSrc_clearRequest(&SRC_DMA_DMA0_CH4);
    IfxSrc_enable(&SRC_DMA_DMA0_CH4);
    DMA_TSR4.U = DMA_ENABLE;
    DMA_TSR5.U = DMA_ENABLE;
    /* 每次启动采图前先清除 ERU 陈旧请求与溢出标志 */
    SCU_FMR.U = 0x12u << 16;
    CAMERA_PCLK_SRC.U = 0x1c05u | (1u << 25) | (1u << 28);
    CAMERA_VSYNC_SRC.U = 0x1c04u | (1u << 25) | (1u << 28);
}

void board_camera_marker_isr(void)
{
    IfxDma_clearChannelInterrupt(&MODULE_DMA, CAMERA_VSYNC_DMA);
    if (camera_state != CAMERA_CAPTURING) {
        return;
    }
    unsigned index = marker_count;
    __dsync();
    /* 若发生中断合并或事务丢失导致后续标记提前写入，立即停止采图并仅保留已确认的前序边界 */
    if (index >= MARKERS || markers[index] == 0 || markers[index + 1] != 0 ||
        DMA_TSR4.B.TRL || DMA_TSR5.B.TRL) {
        stop_capture();
        return;
    }
    marker_ms[index] = board_now_ms();
    marker_count = index + 1;
    if (marker_count == MARKERS) {
        stop_capture();
    }
}

/* ==================== 行消隐定界解包与双场提取 ==================== */

/* 将原始字节流中的 120 行按行尾 0x00 消隐分隔符解包，同时沿两个坐标轴翻转使车头位于图像底部 */
static bool unpack_frame(const volatile uint8_t *start, const volatile uint8_t *end, uint8_t *frame)
{
    const volatile uint8_t *p = start;
    int nominal = (int)(end - start + BOARD_FRAME_HEIGHT / 2) / BOARD_FRAME_HEIGHT;
    uint16_t offsets[BOARD_FRAME_HEIGHT];
    uint8_t widths[BOARD_FRAME_HEIGHT];
    if (nominal < 64 || nominal > 192) {
        return false;
    }
    for (unsigned row = 0; row < BOARD_FRAME_HEIGHT; ++row) {
        int best = 0;
        int cost = 999;
        for (int n = nominal - 6; n <= nominal + 4; ++n) {
            if (end - p > n && p[n] == 0 && p[n - 1] != 0) {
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
        /* 部分完整场内存在个别被拉长的行：仅当 [nominal+5, nominal+8] 区间内
         * 存在唯一合理的非零->零分隔符且整场仍严格解包为 120 行时予以放行。 */
        if (best == 0) {
            for (int n = nominal + 5; n <= nominal + 8 && end - p > n; ++n) {
                if (p[n] == 0 && p[n - 1] != 0) {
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
        while (p < end && *p == 0) {
            ++p;
        }
    }
    if (p != end) {
        return false;
    }
    /* 0x030a 复现实车标定模式，同时对行、列取反（实车上电前请先用非对称靶标核对左右方向） */
    for (unsigned row = 0; row < BOARD_FRAME_HEIGHT; ++row) {
        p = start + offsets[row];
        unsigned width = widths[row];
        unsigned right = (BOARD_FRAME_HEIGHT - row) * BOARD_FRAME_WIDTH - 1;
        for (unsigned x = 0; x < BOARD_FRAME_WIDTH; ++x) {
            frame[right - x] = p[(x * width + width / 2) / BOARD_FRAME_WIDTH];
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
    for (unsigned bit = 0; bit < 8; ++bit) {
        gpio_init((gpio_pin_enum)(P00_0 + bit), GPI, GPIO_LOW, GPI_FLOATING_IN);
    }
    gpio_init(P33_7, GPI, GPIO_LOW, GPI_FLOATING_IN);
    gpio_init(P14_3, GPI, GPIO_LOW, GPI_FLOATING_IN);
    stop_capture();
    /* EICR0 高半字配置 P14.3 PCLK 下降沿路由至 OGU1；
     * EICR2 低半字配置 P33.7 FRAME_VALID 上升沿路由至 OGU0。 */
    SCU_EICR0.U = (SCU_EICR0.U & 0xffffu) | (1u << 24) | (1u << 27) | (1u << 28);
    SCU_EICR2.U = (SCU_EICR2.U & 0xffff0000u) | (1u << 9) | (1u << 10) | (1u << 11);
    SCU_IGCR0.U = (1u << 14) | (2u << 30) | (1u << 20);
#if MYGO_DUAL_CORE
    IfxSrc_init(&SRC_DMA_DMA0_CH4, IfxSrc_Tos_cpu1, DMA_INT_PRIO);
#else
    IfxSrc_init(&SRC_DMA_DMA0_CH4, IfxSrc_Tos_cpu0, DMA_INT_PRIO);
#endif
    return true;
}

static bool read_interval(const volatile uint8_t *raw, uint32_t base, unsigned index,
                          uint8_t *out)
{
    uint32_t first = markers[index];
    uint32_t last = markers[index + 1];
    return base < first && first < last && last < base + RAW_BYTES &&
           unpack_frame(raw + (first - base), raw + (last - base), out);
}

bool board_camera_take(uint8_t frame[BOARD_FRAME_BYTES],
                       uint8_t next_frame[BOARD_FRAME_BYTES], bool *has_next,
                       uint32_t *sequence, uint32_t *completed_ms)
{
    if (has_next != NULL) {
        *has_next = false;
    }
    if (camera_state == CAMERA_CAPTURING &&
        board_now_ms() - capture_started_ms >= CAPTURE_TIMEOUT_MS) {
        bool interrupts = IfxCpu_disableInterrupts();
        if (camera_state == CAMERA_CAPTURING) {
            stop_capture();
        }
        IfxCpu_restoreInterrupts(interrupts);
    }
    if (camera_state != CAMERA_RESETTING || DMA_TSR4.B.RST || DMA_TSR5.B.RST) {
        return false;
    }

    bool ready = false;
    if (marker_count >= 2) {
        uint32_t base = dma_address(raw_words);
        const volatile uint8_t *raw = (const volatile uint8_t *)raw_words;
        __dsync();
        int last = -1;
        for (unsigned i = 0; i + 1 < marker_count; ++i) {
            uint32_t first = markers[i];
            uint32_t end = markers[i + 1];
            if (base < first && first < end && end < base + RAW_BYTES) {
                last = (int)i;
            }
        }
        /* 优先选取最近一对完整相邻场 (i 与 i+1) 供双场恢复使用；若无配对则退回最后一个有效单场 */
        if (last >= 0) {
            for (int i = last - 1; i >= 0; --i) {
                if (read_interval(raw, base, (unsigned)i, frame)) {
                    bool paired = next_frame != NULL && has_next != NULL &&
                                  read_interval(raw, base, (unsigned)(i + 1), next_frame);
                    if (has_next != NULL) {
                        *has_next = paired;
                    }
                    *sequence = ++frame_sequence;
                    *completed_ms = marker_ms[paired ? i + 2 : i + 1];
                    ready = true;
                    break;
                }
            }
            if (!ready && read_interval(raw, base, (unsigned)last, frame)) {
                *sequence = ++frame_sequence;
                *completed_ms = marker_ms[last + 1];
                ready = true;
            }
        }
    }
    start_capture();
    return ready;
}
