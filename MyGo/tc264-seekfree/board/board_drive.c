/**
 * @file board_drive.c
 * @brief 双轮与负压风机 GTM TOM0 PWM 驱动，以及 STM0 CMP1 触发的 110 ms 驱动超时保护。
 *
 * 引脚与定时器映射：
 *   - 左轮：PWM P11.11 / TOUT100 (GTM TOM0 CH14, ALT1)、方向 P11.12
 *   - 右轮：PWM P11.9  / TOUT98  (GTM TOM0 CH12, ALT1)、方向 P11.10
 *   - 风机：PWM P21.2  / TOUT53  (GTM TOM0 CH0,  ALT1)
 *   - 超时中断：STM0 CMP1 -> SRC_STM0SR1 -> CPU0 优先级 230（高于 DMA4 与逐飞延时 CMP0）
 *
 * STM0 独立于控制循环计时，切断输出依赖 CPU0 执行 ISR。CPU0 停止执行或持续屏蔽中断时，
 * CMP1 不会自行切换 PWM 管脚。上电复位至进入 core0_main 前的电平由硬件决定。
 * MYGO_ENABLE_DRIVE 默认为 0（保留引脚低电平及定时器自检，并拒绝非零出力），
 * 仅在台架波形验收和跑车构建时显式定义 MYGO_ENABLE_DRIVE=1。
 */
#include "board.h"
#include "drive_output.h"

#include "IfxCpu.h"
#include "IfxCpu_Irq.h"
#include "IfxGtm.h"
#include "IfxGtm_Cmu.h"
#include "IfxPort_reg.h"
#include "IfxSrc.h"
#include "IfxStm.h"
#include "isr_config.h"

#ifndef MYGO_ENABLE_DRIVE
#define MYGO_ENABLE_DRIVE 0
#endif

#if MYGO_ENABLE_DRIVE != 0 && MYGO_ENABLE_DRIVE != 1
#error MYGO_ENABLE_DRIVE must be 0 or 1
#endif

/* CPU0 中断优先级 230：必须严格高于相机 DMA4 (60) 与逐飞延时比较器 CMP0 (220) */
#define DRIVE_GUARD_PRIORITY 230
#if DRIVE_GUARD_PRIORITY <= DMA_INT_PRIO || DRIVE_GUARD_PRIORITY <= 220
#error Drive guard must have a distinct vector above camera DMA and STM0 delay
#endif

/* ==================== 引脚位掩码与 GTM TOM 通道定义 ==================== */
enum {
    DRIVE_GUARD_MS = 110,        /* 驱动刷新看门狗超时 (ms) */
    FAN_PROBE_INTERVAL_MS = 250, /* 风机脉冲周期性复检间隔 (ms) */
    FAN_PROBE_WINDOW_MS = 50,    /* 非阻塞跨周期电平跳变观察窗口 (ms) */
    WHEEL_PWM_HZ = 16000,        /* 轮驱 PWM 载波频率 16 kHz (FXCLK0) */
    WHEEL_TOM_CTRL = 0x0800u,    /* 高电平有效 PWM，时钟源选择 FXCLK0 (GTM 全局时钟 / 1) */
    FAN_PWM_HZ = 1000,           /* 负压风机 PWM 载波频率 1 kHz (FXCLK1) */
    FAN_PWM_CLOCK_DIVIDER = 16,  /* 使用 FXCLK1 = GTM 全局时钟 / 16 */
    FAN_TOM_CTRL = 0x1800u,      /* 高电平有效 PWM，时钟源选择 FXCLK1 (GTM 全局时钟 / 16) */
    LEFT_PWM_PIN = 1u << 11,
    LEFT_DIR_PIN = 1u << 12,
    RIGHT_PWM_PIN = 1u << 9,
    RIGHT_DIR_PIN = 1u << 10,
    WHEEL_PINS = LEFT_PWM_PIN | LEFT_DIR_PIN | RIGHT_PWM_PIN | RIGHT_DIR_PIN,
    FAN_PIN = 1u << 2,
    LEFT_PWM_ALT = 1u << 27,
    RIGHT_PWM_ALT = 1u << 11,
    WHEEL_PWM_ALT = LEFT_PWM_ALT | RIGHT_PWM_ALT,
    FAN_PWM_ALT = 1u << 19,
    STM_CMP1_CLEAR = 1u << 2
};

#define LEFT_TOM (MODULE_GTM.TOM[0].CH14)
#define RIGHT_TOM (MODULE_GTM.TOM[0].CH12)
#define FAN_TOM (MODULE_GTM.TOM[0].CH0)

static uint32_t ticks_per_ms;
static uint32_t wheel_pwm_period;
static uint32_t fan_pwm_period;
#if MYGO_ENABLE_DRIVE
static WheelDirection wheel_direction[2];
#endif
static volatile bool guard_armed;
static volatile bool expired;
static volatile uint32_t deadline;
static bool pwm_configured;
static bool ready;
static volatile uint32_t fan_compare;
static volatile uint32_t fan_checked_at;
static volatile uint32_t fan_probe_start;
static volatile unsigned fan_seen;
static volatile bool fan_checked;
static volatile bool fan_probing;

/* ==================== GPIO 安全态与 STM0 CMP1 超时保护 ==================== */

static uint32_t timer_now(void)
{
    return IfxStm_getLower(&MODULE_STM0);
}

static bool deadline_reached(void)
{
    /* 看门狗窗口 (110 ms) 远小于 32 位 STM0 低字半周期 */
    return guard_armed && (timer_now() - deadline < UINT32_C(0x80000000)
                            || STM0_ICR.B.CMP1IR != 0u);
}

static void wheel_pins_low(void)
{
    /* 先将输出锁存器预置为低，再切换为 GPIO 推挽输出。 */
    P11_OMR.U = (uint32_t)WHEEL_PINS << 16;
    P11_IOCR8.U = (P11_IOCR8.U & ~0xf8f8f800u) | 0x80808000u;
    P11_IOCR12.U = (P11_IOCR12.U & ~0xf8u) | 0x80u;
}

static void fan_pin_low(void)
{
    P21_OMR.U = (uint32_t)FAN_PIN << 16;
    P21_IOCR0.U = (P21_IOCR0.U & ~0xf80000u) | 0x800000u;
}

void board_drive_safe_pins_init(void)
{
    wheel_pins_low();
    fan_pin_low();
}

static void wheels_off(void)
{
    wheel_pins_low();
    if (pwm_configured) {
        LEFT_TOM.SR1.U = 0;
        RIGHT_TOM.SR1.U = 0;
    }
}

static void fan_off(void)
{
    fan_pin_low();
    if (pwm_configured) {
        FAN_TOM.SR1.U = 0;
    }
    fan_compare = 0;
    fan_checked = false;
    fan_probing = false;
    fan_seen = 0u;
}

void board_fan_service(void)
{
    if (fan_probing && fan_compare != 0u) {
        fan_seen |= (P21_IN.U & FAN_PIN) != 0u ? 2u : 1u;
    }
}

static void clear_guard_request(void)
{
    STM0_ISCR.U = STM_CMP1_CLEAR;
    IfxSrc_clearRequest(&SRC_STM0SR1);
}

static void cut_power(void)
{
    /* 仅由 CPU0 在关中断上下文或高优先级看门狗 ISR 内调用 */
    wheels_off();
    fan_off();
    STM0_ICR.B.CMP1EN = 0;
    clear_guard_request();
    guard_armed = false;
}

void board_wheels_off(void)
{
    boolean interrupts = IfxCpu_disableInterrupts();
    wheels_off();
    IfxCpu_restoreInterrupts(interrupts);
}

void board_drive_cut(void)
{
    boolean interrupts = IfxCpu_disableInterrupts();
    if (deadline_reached()) {
        expired = true;
    }
    cut_power();
    IfxCpu_restoreInterrupts(interrupts);
}

void board_drive_guard_isr(void)
{
    if (guard_armed) {
        expired = true;
        cut_power();
    } else {
        clear_guard_request();
    }
}

IFX_INTERRUPT(mygo_drive_guard_irq, 0, DRIVE_GUARD_PRIORITY)
{
    board_drive_guard_isr();
}

/* ==================== GTM TOM0 PWM 初始化与上电自检 ==================== */

static void setup_tom_channel(volatile Ifx_GTM_TOM_CH *channel, uint32_t ctrl, uint32_t period)
{
    /* 高电平有效 PWM，按通道分别绑定 FXCLK0 (16 kHz) 或 FXCLK1 (1 kHz) */
    channel->CTRL.U = ctrl;
    channel->CN0.U = 0u;
    channel->CM0.U = period;
    channel->SR0.U = period;
    channel->CM1.U = period / 2u;
    channel->SR1.U = period / 2u;
}

static bool check_tom_outputs(void)
{
    uint32_t start;
    uint32_t samples = 0;
    uint32_t left = 0;
    uint32_t right = 0;
    uint32_t fan = 0;
    /* 在外部引脚保持 GPIO 低电平的前提下，通过 TOM 内部 STAT 位验证 50% 占空比波形 */
    IfxStm_waitTicks(&MODULE_STM0, 2u * ticks_per_ms);
    start = timer_now();
    while (timer_now() - start < 8u * ticks_per_ms) {
        left += LEFT_TOM.STAT.U & 1u;
        right += RIGHT_TOM.STAT.U & 1u;
        fan += FAN_TOM.STAT.U & 1u;
        ++samples;
    }
    return samples != 0u
        && left * 1000u / samples >= 465u && left * 1000u / samples <= 535u
        && right * 1000u / samples >= 465u && right * 1000u / samples <= 535u
        && fan * 1000u / samples >= 465u && fan * 1000u / samples <= 535u;
}

static bool init_pwm(void)
{
    static const uint32_t wheel_enable = (2u << 8) | (2u << 12);
    float frequency;
    IfxGtm_enable(&MODULE_GTM);
    if ((GTM_CLC.U & 3u) != 0u || GTM_CMU_GCLK_NUM.U == 0u
        || GTM_CMU_GCLK_NUM.U != GTM_CMU_GCLK_DEN.U) {
        return false;
    }
    frequency = IfxGtm_Cmu_getModuleFrequency(&MODULE_GTM);
    if (!(frequency >= 1600000.0f && frequency <= 200000000.0f)) {
        return false;
    }
    wheel_pwm_period = (uint32_t)frequency / WHEEL_PWM_HZ;
    fan_pwm_period = (uint32_t)frequency / (FAN_PWM_CLOCK_DIVIDER * FAN_PWM_HZ);
    if (wheel_pwm_period < 2u || fan_pwm_period < 2u) {
        return false;
    }
    GTM_CMU_FXCLK_CTRL.U = 0;
    GTM_CMU_CLK_EN.U = 2u << 22;
    GTM_INOUTSEL_T_OUTSEL6.U &= ~0x330u;
    GTM_INOUTSEL_T_OUTSEL3.U &= ~(3u << 10);
    setup_tom_channel(&LEFT_TOM, WHEEL_TOM_CTRL, wheel_pwm_period);
    setup_tom_channel(&RIGHT_TOM, WHEEL_TOM_CTRL, wheel_pwm_period);
    setup_tom_channel(&FAN_TOM, FAN_TOM_CTRL, fan_pwm_period);
    pwm_configured = true;
    GTM_TOM0_TGC1_ENDIS_CTRL.U = wheel_enable;
    GTM_TOM0_TGC1_OUTEN_CTRL.U = wheel_enable;
    GTM_TOM0_TGC1_GLB_CTRL.U = (wheel_enable << 16) | 1u;
    GTM_TOM0_TGC0_ENDIS_CTRL.U = 2u;
    GTM_TOM0_TGC0_OUTEN_CTRL.U = 2u;
    GTM_TOM0_TGC0_GLB_CTRL.U = (2u << 16) | 1u;
    return check_tom_outputs();
}

static bool test_guard(void)
{
    boolean interrupts = IfxCpu_disableInterrupts();
    if (!interrupts) {
        return false;
    }
    STM0_ICR.B.CMP1EN = 0;
    STM0_ICR.B.CMP1OS = 1;
    STM0_CMCON.B.MSIZE1 = 31;
    STM0_CMCON.B.MSTART1 = 0;
    IfxSrc_init(&SRC_STM0SR1, IfxSrc_Tos_cpu0, DRIVE_GUARD_PRIORITY);
    IfxSrc_enable(&SRC_STM0SR1);
    clear_guard_request();
    deadline = timer_now() + 3u * ticks_per_ms;
    STM0_CMP1.U = deadline;
    guard_armed = true;
    STM0_ICR.B.CMP1EN = 1;
    IfxCpu_restoreInterrupts(interrupts);
    IfxStm_waitTicks(&MODULE_STM0, 6u * ticks_per_ms);
    /* 必须确认是硬件中断 ISR（而非前台轮询）置位了 expired 标志 */
    if (!expired) {
        return false;
    }
    expired = false;
    return true;
}

bool board_drive_init(void)
{
    float frequency;
    board_drive_cut();
    if (expired) {
        return false;
    }
    if (ready) {
        return true;
    }
    frequency = IfxStm_getFrequency(&MODULE_STM0);
    if (!(frequency >= 10000000.0f && frequency <= 200000000.0f)) {
        return false;
    }
    ticks_per_ms = (uint32_t)frequency / 1000u;
    IfxStm_waitTicks(&MODULE_STM0, 5u * ticks_per_ms);
    if ((P11_IN.U & WHEEL_PINS) != 0u || (P21_IN.U & FAN_PIN) != 0u
        || !init_pwm() || !test_guard()) {
        board_drive_cut();
        return false;
    }
    board_drive_cut();
    /* 等待零比较影子值在下一 PWM 周期生效后再允许开放引脚复用 */
    IfxStm_waitTicks(&MODULE_STM0, 2u * ticks_per_ms);
    ready = LEFT_TOM.CM1.U == 0u && RIGHT_TOM.CM1.U == 0u && FAN_TOM.CM1.U == 0u;
    return ready;
}

bool board_drive_expired(void)
{
    boolean interrupts = IfxCpu_disableInterrupts();
    if (deadline_reached()) {
        expired = true;
        cut_power();
    }
    IfxCpu_restoreInterrupts(interrupts);
    return expired;
}

/* ==================== 实时占空比下发与风机电气检测 ==================== */

bool board_drive_apply(int left_permille, int right_permille, int fan_permille)
{
#if MYGO_ENABLE_DRIVE
    boolean interrupts;
    bool was_armed;
    uint32_t old_deadline;
    uint32_t direction;
    uint32_t fan;
#endif

    if (left_permille == 0 && right_permille == 0 && fan_permille == 0) {
        board_drive_cut();
        return ready && !expired;
    }

#if !MYGO_ENABLE_DRIVE
    board_drive_cut();
    return false;
#else
    if (!ready || left_permille < -MYGO_PWM_LIMIT || left_permille > MYGO_PWM_LIMIT
        || right_permille < -MYGO_PWM_LIMIT || right_permille > MYGO_PWM_LIMIT
        || fan_permille <= 0 || fan_permille > 1000) {
        board_drive_cut();
        return false;
    }

    interrupts = IfxCpu_disableInterrupts();
    if (!interrupts || expired || deadline_reached()) {
        expired = expired || deadline_reached();
        cut_power();
        IfxCpu_restoreInterrupts(interrupts);
        return false;
    }

    was_armed = guard_armed;
    old_deadline = deadline;
    deadline = timer_now() + DRIVE_GUARD_MS * ticks_per_ms;
    STM0_CMP1.U = deadline;
    /* 若在刷新比较寄存器的间隙恰巧越过上一超时点，立即切断输出 */
    if (was_armed && (timer_now() - old_deadline < UINT32_C(0x80000000)
                      || STM0_ICR.B.CMP1IR != 0u)) {
        expired = true;
        cut_power();
        IfxCpu_restoreInterrupts(interrupts);
        return false;
    }
    guard_armed = true;
    STM0_ICR.B.CMP1EN = 1;

    fan = fan_pwm_period * (uint32_t)fan_permille / 1000u;
    fan_compare = fan;
    FAN_TOM.SR1.U = fan;
    P21_IOCR0.U |= FAN_PWM_ALT;
    uint32_t now = board_now_ms();
    left_permille = wheel_commutate(&wheel_direction[0], left_permille, now);
    right_permille = wheel_commutate(&wheel_direction[1], right_permille, now);
    if (left_permille == 0 && right_permille == 0) {
        wheels_off();
    } else {
        P11_IOCR8.U &= ~((left_permille ? 0u : LEFT_PWM_ALT) | (right_permille ? 0u : RIGHT_PWM_ALT));
        direction = (left_permille > 0 ? LEFT_DIR_PIN : 0u)
                    | (right_permille > 0 ? RIGHT_DIR_PIN : 0u);
        P11_OMR.U = direction | (((LEFT_DIR_PIN | RIGHT_DIR_PIN) & ~direction) << 16);
        LEFT_TOM.SR1.U = wheel_pwm_period * (uint32_t)(left_permille >= 0 ? left_permille : -left_permille) / 1000u;
        RIGHT_TOM.SR1.U = wheel_pwm_period * (uint32_t)(right_permille >= 0 ? right_permille : -right_permille) / 1000u;
        /* 任意单轮目标为 0 时立即将该轮 PWM 脚拉回 GPIO 低电平 */
        P11_IOCR8.U = (P11_IOCR8.U & ~(uint32_t)WHEEL_PWM_ALT)
                        | (left_permille ? LEFT_PWM_ALT : 0u)
                        | (right_permille ? RIGHT_PWM_ALT : 0u);
    }
    board_fan_service();
    IfxCpu_restoreInterrupts(interrupts);
    return true;
#endif
}

bool board_fan_signal_ok(void)
{
    uint32_t start;
    if (board_drive_expired() || !ready || fan_compare == 0u
        || FAN_TOM.CM1.U != fan_compare || (P21_IOCR0.U & FAN_PWM_ALT) == 0u) {
        board_drive_cut();
        return false;
    }
    start = timer_now();
    if (fan_checked && start - fan_checked_at < FAN_PROBE_INTERVAL_MS * ticks_per_ms) {
        return true;
    }
    /* 无风机转速反馈线：每 250 ms 启动一次跨周期非阻塞采样，避免忙等占满 2 ms 控制周期 */
    if (!fan_probing) {
        fan_probing = true;
        fan_probe_start = start;
        fan_seen = 0u;
    }
    board_fan_service();
    if (fan_seen == 3u) {
        fan_checked_at = start;
        fan_checked = true;
        fan_probing = false;
        return true;
    }
    if (start - fan_probe_start >= FAN_PROBE_WINDOW_MS * ticks_per_ms || board_drive_expired()) {
        board_drive_cut();
        return false;
    }
    return true;
}
