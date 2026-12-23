/**
 * @file wheel_speed.h
 * @brief 编码器滤波轮速估计、目标方向跟踪与时间新鲜度辅助接口。
 *
 * 物理量单位：轮速为千分之一圈/秒 (mrps)，时间为毫秒 (ms)，PWM 占空比上限为千分比 (‰)。
 */
#ifndef MYGO_WHEEL_SPEED_H
#define MYGO_WHEEL_SPEED_H

/* 单轮观测与安全状态（用于堵转/反转互锁及滤波轮速跟踪） */
#include <stdbool.h>
#include "vehicle_model.h"

typedef struct {
    int speed;      /* 一阶低通滤波后的实测轮速 (mrps) */
    int sign;       /* 当前指令请求方向 (+1=正转, 0=零速, -1=反转) */
    int sign_ms;    /* 当前方向指令持续保持时间 (ms) */
    int stall_ms;   /* 高占空比下持续低速堵转累计时间 (ms) */
    int rev_ms;             /* Continuous reverse feedback, excluding glitches. */
    uint8_t glitch_streak;
    bool glitch_this_tick;
    bool tracking_reverse; /* Sustained negative input after the 15-tick hold. */
} WheelLoop;

enum {
    RUN_DUTY_LIMIT = MYGO_PWM_LIMIT,   /* 单轮最大允许驱动占空比 (750‰ = 75%) */
    LEFT_BREAKAWAY = 110,   /* 左轮直道起转静摩擦基准补偿 (‰) */
    RIGHT_BREAKAWAY = 135,  /* 右轮直道起转静摩擦基准补偿 (‰) */
    OUTER_BREAKAWAY = 150   /* 弯道外侧轮起转静摩擦基准补偿 (‰) */
};

/* 判断时间戳 completed 是否在 checked 的 limit 容限内（无符号相减自动兼容 32 位回卷） */
int sample_is_fresh(unsigned completed, unsigned checked, unsigned limit);

/* 按本周期编码器脉冲增量更新一阶低通滤波轮速 (mrps) */
void wheel_observe(WheelLoop *w, int steps, int cpr, int dt);

/* 记录本周期目标轮速方向并累计同向保持时长（不改动独立的底盘 PI 分配状态） */
void wheel_record_target(WheelLoop *w, int goal, int dt);

#endif
