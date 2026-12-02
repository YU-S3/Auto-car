/**
 * @file chassis_allocator.h
 * @brief 偏航优先底盘物理 PWM 分配器（含电压前馈、可选偏航 LESO）与直道二阶跟踪微分器 (TD)。
 */
#ifndef MYGO_CHASSIS_ALLOCATOR_H
#define MYGO_CHASSIS_ALLOCATOR_H

#include <math.h>
#include "course_dynamics.h"

/* ==================== 二阶线性跟踪微分器 (TD) ==================== */

/* 直道横向偏差滤波与平滑微分状态（抑制像素抖动与画龙） */
typedef struct {
    float v1;         /* 跟踪滤波后的横向位置输出 (mm) */
    float v2;         /* 平滑微分后的横向速度估计 (mm/s) */
    int initialized;  /* 首帧初始化标志 */
} StraightTD;

static inline void straight_td_reset(StraightTD *td)
{
    td->v1 = 0.f;
    td->v2 = 0.f;
    td->initialized = 0;
}

/* 临界阻尼二阶线性跟踪微分器：dv1/dt = v2, dv2/dt = w^2*(u - v1) - 2*zeta*w*v2 */
static inline void straight_td_update(StraightTD *td, float input,
                                      float freq_hz, float damp, float dt_s)
{
    if (!td->initialized) {
        td->v1 = input;
        td->v2 = 0.f;
        td->initialized = 1;
        return;
    }
    if (dt_s <= 0.f) return;
    if (dt_s > 0.020f) dt_s = 0.020f;
    const float omega = 6.2831853f * freq_hz;
    const float ddy = omega * omega * (input - td->v1) - 2.f * damp * omega * td->v2;
    td->v2 += dt_s * ddy;
    td->v1 += dt_s * td->v2;
}

/* 带死区滞回的滤波误差：|v1| <= deadband 时输出 0，仅靠陀螺阻尼稳住直道中心 */
static inline float straight_td_deadband_error(const StraightTD *td, float deadband)
{
    if (!td->initialized || fabsf(td->v1) <= deadband) return 0.f;
    return td->v1 > 0.f ? (td->v1 - deadband) : (td->v1 + deadband);
}

/* ==================== 统一底盘物理 PWM 分配器 ==================== */

/* 底盘分配目标指令（SI 物理量 + 低速起转静摩擦补偿） */
typedef struct {
    float target_rps;      /* 目标平均轮速 (rps, 转/秒) */
    float accel_rps2;      /* 前馈平均轮加速度 (rps^2) */
    float yaw_goal;        /* 目标偏航角速度 (rad/s, 左转为正) */
    float yaw_slope;       /* 前馈偏航角加速度 (rad/s^2) */
    float turn_mix;        /* 直道/弯道动力学混合系数 [0=纯直道, 1=纯弯道] */
    int breakaway_left;    /* 左轮低速静摩擦起转基准占空比 (‰, 0=关闭) */
    int breakaway_right;   /* 右轮低速静摩擦起转基准占空比 (‰, 0=关闭) */
} ChassisTarget;

/* 底盘分配器跨周期内部状态 */
typedef struct {
    float speed_integral;  /* 平均轮速 PI 积分项 */
    float eso_rate;        /* 偏航线性扩张状态观测器 (LESO) 估计角速度 (rad/s) */
    float eso_dist;        /* 偏航 LESO 估计总扰动加速度 (rad/s^2) */
} ChassisAllocator;

static inline float chassis_clip(float v, float lo, float hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

static inline float chassis_mix(float a, float b, float u)
{
    return a + u * (b - a);
}

/* 复位底盘分配器积分项及 LESO 状态 */
static inline void chassis_allocator_reset(ChassisAllocator *a)
{
    a->speed_integral = 0.f;
    a->eso_rate = 0.f;
    a->eso_dist = 0.f;
}

/* 可选偏航线性扩张状态观测器 (LESO) 在线更新（默认由 MYGO_ENABLE_YAW_ESO 开关控制） */
static inline void chassis_eso_update(ChassisAllocator *a, float yaw_goal,
                                      int yaw_cdps, int turning, float dt_s)
{
#if MYGO_ENABLE_YAW_ESO
    const float meas_rate = (float)yaw_cdps / 5729.58f;
    const float err_eso = meas_rate - a->eso_rate;
    const float b1 = 2.f * COURSE_YAW_ESO_BW;
    const float b2 = COURSE_YAW_ESO_BW * COURSE_YAW_ESO_BW;
    const float tau = turning ? COURSE_YAW_TAU_PIVOT_BASE_S : COURSE_YAW_TAU_STRAIGHT_S;
    const float accel_cmd = (yaw_goal - meas_rate) / (tau > .012f ? tau : .012f);
    a->eso_rate += dt_s * (a->eso_dist + accel_cmd + b1 * err_eso);
    a->eso_dist = chassis_clip(a->eso_dist + dt_s * (b2 * err_eso),
                               -COURSE_YAW_ESO_CLAMP, COURSE_YAW_ESO_CLAMP);
#else
    (void)a;
    (void)yaw_goal;
    (void)yaw_cdps;
    (void)turning;
    (void)dt_s;
#endif
}

/* 偏航优先物理 PWM 分配：融合电压前馈、条件抗积分饱和、反向大误差积分泄放、
 * 电池压降总预算限幅以及低速段静摩擦起转地板补偿。 */
static inline void chassis_allocate(ChassisAllocator *a, const ChassisTarget *t,
                                    float mean_rps, int yaw_cdps, int cv,
                                    int budget, int dt_ms, int duty[2])
{
    const float u = chassis_clip(t->turn_mix, 0.f, 1.f);
    const float wheel_gain = chassis_mix(COURSE_MEAN_GAIN_STRAIGHT, COURSE_MEAN_GAIN_PIVOT, u);
    const float motor_tau = chassis_mix(COURSE_MOTOR_TAU_STRAIGHT_S, COURSE_MOTOR_TAU_PIVOT_S, u);
    const float supply = COURSE_NOMINAL_VOLTAGE_CV /
                         ((float)cv > COURSE_MIN_VOLTAGE_COMP_CV ? (float)cv : COURSE_MIN_VOLTAGE_COMP_CV);
    const float error = t->target_rps - mean_rps;

    if (error * a->speed_integral < 0.f && fabsf(error) > 4.f) {
        a->speed_integral *= 0.94f;
    }

    float mean = (t->target_rps + motor_tau * t->accel_rps2 +
                  .85f * error + 3.f * a->speed_integral) * supply / wheel_gain
                 + u * COURSE_PIVOT_FEED_OFFSET;
    const float requested_mean = mean;
    mean = chassis_clip(mean, 0.f, COURSE_MAX_MEAN_DUTY);

    const float car_speed = chassis_clip((mean_rps - 8.f) / 32.f, 0.f, 1.f);
    const float turn_gain = COURSE_YAW_GAIN_PIVOT_BASE - COURSE_YAW_GAIN_PIVOT_SLOPE * car_speed;
    const float turn_tau = COURSE_YAW_TAU_PIVOT_BASE_S + COURSE_YAW_TAU_PIVOT_SLOPE_S * car_speed;
    const float rate = (float)yaw_cdps / 5729.58f;
    float correction = t->yaw_slope + 12.f * (t->yaw_goal - rate);
#if MYGO_ENABLE_YAW_ESO
    correction -= a->eso_dist;
#endif
    const float turn_diff = (t->yaw_goal + turn_tau * correction) * supply / turn_gain
                            - COURSE_OFFSET_PIVOT * mean;
    const float straight_diff = (t->yaw_goal + COURSE_YAW_TAU_STRAIGHT_S * correction) * supply /
                                COURSE_YAW_GAIN_STRAIGHT - COURSE_OFFSET_STRAIGHT * mean;

    const float total = .001f * (float)(budget < 0 ? 0 : budget);
    const float wheel_cap = COURSE_MAX_WHEEL_DUTY < total ? COURSE_MAX_WHEEL_DUTY : total;
    const float straight_cap = wheel_cap < COURSE_STRAIGHT_DIFF_SPAN ? wheel_cap : COURSE_STRAIGHT_DIFF_SPAN;

    float diff = chassis_mix(chassis_clip(straight_diff, -straight_cap, straight_cap),
                             chassis_clip(turn_diff, -wheel_cap, wheel_cap), u);
    diff = chassis_clip(diff, -wheel_cap, wheel_cap);
    const float mean_lo = .5f * fabsf(diff);
    const float mean_hi_cap = COURSE_MAX_WHEEL_DUTY - .5f * fabsf(diff);
    const float mean_hi = .5f * total < mean_hi_cap ? .5f * total : mean_hi_cap;
    mean = chassis_clip(mean, mean_lo, mean_hi < mean_lo ? mean_lo : mean_hi);

    if ((error < 0.f && mean <= requested_mean + .0005f) ||
        (error > 0.f && mean >= requested_mean - .0005f)) {
        a->speed_integral = chassis_clip(a->speed_integral + error * (.001f * (float)dt_ms),
                                         -1.5f, 1.5f);
    }

    int d0 = (int)(1000.f * (mean - .5f * diff) + .5f);
    int d1 = (int)(1000.f * (mean + .5f * diff) + .5f);

    if (t->target_rps > 0.5f && mean_rps < 3.0f) {
        const float fade = chassis_clip(1.f - mean_rps / 3.0f, 0.f, 1.f);
        const int floor_l = (int)((float)t->breakaway_left * fade);
        const int floor_r = (int)((float)t->breakaway_right * fade);
        if (d0 > 0 && d0 < floor_l) d0 = floor_l;
        if (d1 > 0 && d1 < floor_r) d1 = floor_r;
    }

    if (d0 < 0) d0 = 0; else if (d0 > 750) d0 = 750;
    if (d1 < 0) d1 = 0; else if (d1 > 750) d1 = 750;
    if (d0 + d1 > budget) {
        const int excess = d0 + d1 - budget;
        if (d0 >= d1) d0 = d0 > excess ? d0 - excess : 0;
        else d1 = d1 > excess ? d1 - excess : 0;
    }
    duty[0] = d0;
    duty[1] = d1;
}

#endif
