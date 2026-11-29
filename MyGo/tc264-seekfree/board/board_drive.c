#include "board.h"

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

/* CPU0 vector above DMA4 (60) and the Seekfree delay compare (220). */
#define DRIVE_GUARD_PRIORITY 230
#if DRIVE_GUARD_PRIORITY <= DMA_INT_PRIO || DRIVE_GUARD_PRIORITY <= 220
#error Drive guard must have a distinct vector above camera DMA and STM0 delay
#endif

enum {
    DRIVE_GUARD_MS = 110,
    PWM_HZ = 1000,
    PWM_CLOCK_DIVIDER = 16,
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

/* P11.11/TOUT100, P11.9/TOUT98 and P21.2/TOUT53, all ALT1. */
#define LEFT_TOM (MODULE_GTM.TOM[0].CH14)
#define RIGHT_TOM (MODULE_GTM.TOM[0].CH12)
#define FAN_TOM (MODULE_GTM.TOM[0].CH0)

static uint32_t ticks_per_ms;
static uint32_t pwm_period;
static volatile bool guard_armed;
static volatile bool expired;
static volatile uint32_t deadline;
static bool pwm_configured;
static bool ready;
static volatile uint32_t fan_compare;
static volatile uint32_t fan_checked_at;
static volatile bool fan_checked;

static uint32_t timer_now(void)
{
    return IfxStm_getLower(&MODULE_STM0);
}

static bool deadline_reached(void)
{
    /* The armed interval is far below half a TIM0 wrap. */
    return guard_armed && (timer_now() - deadline < UINT32_C(0x80000000)
                            || STM0_ICR.B.CMP1IR != 0u);
}

static void wheels_off(void)
{
    /* Preload GPIO low, disconnect PWM and then clear the TOM shadow. */
    P11_OMR.U = (uint32_t)WHEEL_PINS << 16;
    P11_IOCR8.U = (P11_IOCR8.U & ~0xf8f8f800u) | 0x80808000u;
    P11_IOCR12.U = (P11_IOCR12.U & ~0xf8u) | 0x80u;
    if (pwm_configured) {
        LEFT_TOM.SR1.U = 0;
        RIGHT_TOM.SR1.U = 0;
    }
}

static void fan_off(void)
{
    P21_OMR.U = (uint32_t)FAN_PIN << 16;
    P21_IOCR0.U = (P21_IOCR0.U & ~0xf80000u) | 0x800000u;
    if (pwm_configured) {
        FAN_TOM.SR1.U = 0;
    }
    fan_compare = 0;
    fan_checked = false;
}

static void clear_guard_request(void)
{
    STM0_ISCR.U = STM_CMP1_CLEAR;
    IfxSrc_clearRequest(&SRC_STM0SR1);
}

static void cut_power(void)
{
    /* Called only by CPU0, either with interrupts masked or by the guard. */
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

static void setup_tom_channel(volatile Ifx_GTM_TOM_CH *channel)
{
    /* Active high PWM, FXCLK1 (global GTM clock divided by 16). */
    channel->CTRL.U = 0x1800u;
    channel->CN0.U = 0u;
    channel->CM0.U = pwm_period;
    channel->SR0.U = pwm_period;
    channel->CM1.U = pwm_period / 2u;
    channel->SR1.U = pwm_period / 2u;
}

static bool check_tom_outputs(void)
{
    uint32_t start;
    uint32_t samples = 0;
    uint32_t left = 0;
    uint32_t right = 0;
    uint32_t fan = 0;
    /* Exercise the internal TOM status with pads still driven as GPIO low. */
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
    pwm_period = (uint32_t)frequency / (PWM_CLOCK_DIVIDER * PWM_HZ);
    GTM_CMU_FXCLK_CTRL.U = 0;
    GTM_CMU_CLK_EN.U = 2u << 22;
    GTM_INOUTSEL_T_OUTSEL6.U &= ~0x330u;
    GTM_INOUTSEL_T_OUTSEL3.U &= ~(3u << 10);
    setup_tom_channel(&LEFT_TOM);
    setup_tom_channel(&RIGHT_TOM);
    setup_tom_channel(&FAN_TOM);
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
    /* Inspect the ISR result before any foreground timeout check can set it. */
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
    /* Allow the zero shadows to become active before enabling pin muxes. */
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
    if (!ready || left_permille < 0 || left_permille > 1000
        || right_permille < 0 || right_permille > 1000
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
    /* Catch the previous deadline if it passed during the refresh writes. */
    if (was_armed && (timer_now() - old_deadline < UINT32_C(0x80000000)
                      || STM0_ICR.B.CMP1IR != 0u)) {
        expired = true;
        cut_power();
        IfxCpu_restoreInterrupts(interrupts);
        return false;
    }
    guard_armed = true;
    STM0_ICR.B.CMP1EN = 1;

    fan = pwm_period * (uint32_t)fan_permille / 1000u;
    if (fan != fan_compare) {
        fan_checked = false;
    }
    fan_compare = fan;
    FAN_TOM.SR1.U = fan;
    P21_IOCR0.U |= FAN_PWM_ALT;
    if (left_permille == 0 && right_permille == 0) {
        wheels_off();
    } else {
        direction = (left_permille ? LEFT_DIR_PIN : 0u)
                    | (right_permille ? RIGHT_DIR_PIN : 0u);
        P11_OMR.U = direction | (((LEFT_DIR_PIN | RIGHT_DIR_PIN) & ~direction) << 16);
        LEFT_TOM.SR1.U = pwm_period * (uint32_t)left_permille / 1000u;
        RIGHT_TOM.SR1.U = pwm_period * (uint32_t)right_permille / 1000u;
        /* Each zero-command wheel goes immediately to GPIO low. */
        P11_IOCR8.U = (P11_IOCR8.U & ~(uint32_t)WHEEL_PWM_ALT)
                        | (left_permille ? LEFT_PWM_ALT : 0u)
                        | (right_permille ? RIGHT_PWM_ALT : 0u);
    }
    IfxCpu_restoreInterrupts(interrupts);
    return true;
#endif
}

bool board_fan_signal_ok(void)
{
    uint32_t start;
    unsigned seen = 0;
    if (board_drive_expired() || !ready || fan_compare == 0u
        || FAN_TOM.CM1.U != fan_compare || (P21_IOCR0.U & FAN_PWM_ALT) == 0u) {
        board_drive_cut();
        return false;
    }
    start = timer_now();
    if (fan_checked && start - fan_checked_at < 250u * ticks_per_ms) {
        return true;
    }
    /* Fan RPM is not measured. Require both electrical levels on the PWM pad. */
    do {
        seen |= (P21_IN.U & FAN_PIN) != 0u ? 2u : 1u;
    } while (seen != 3u && timer_now() - start < 2u * ticks_per_ms);
    if (seen != 3u || board_drive_expired()) {
        board_drive_cut();
        return false;
    }
    fan_checked_at = timer_now();
    fan_checked = true;
    return true;
}
