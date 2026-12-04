/**
 * @file outer_lap_params.h
 * @brief 照片路线高低速采样节拍、双速度档位参数与左右编码器单圈定标常量。
 *
 * 参数来源：2026-11-27 实车快照 tc264-outer-lap-cruise-8-1 与 11-29 高速机电标定。
 */
#ifndef MYGO_OUTER_LAP_PARAMS_H
#define MYGO_OUTER_LAP_PARAMS_H

#include "course_dynamics.h"

/* ==================== 高低速模式编译开关 ==================== */
#ifndef MYGO_HIGH_SPEED_MODE
#define MYGO_HIGH_SPEED_MODE MYGO_ENABLE_SURVEY_SPRINT
#endif

_Static_assert(!MYGO_ENABLE_SURVEY_SPRINT || MYGO_HIGH_SPEED_MODE,
               "The surveyed sprint requires MYGO_HIGH_SPEED_MODE=1");

#if MYGO_HIGH_SPEED_MODE
enum {
#if MYGO_ENABLE_SURVEY_SPRINT
    MYGO_DEFAULT_STRAIGHT_MRPS = 54000,
    MYGO_DEFAULT_MAX_WHEEL_MRPS = 60000,
#else
    MYGO_DEFAULT_STRAIGHT_MRPS = 40000,   /* 高速档默认巡航轮速 (40.0 圈/秒，实际受视距与倍率约束) */
    MYGO_DEFAULT_MAX_WHEEL_MRPS = 48000,  /* 高速档单轮目标轮速上限 (48.0 圈/秒) */
#endif
    MYGO_DEFAULT_APPROACH_MRPS = 14000,   /* 高速档入弯逼近参考轮速 (14.0 圈/秒) */
    MYGO_DEFAULT_GAP_MRPS = 10000,        /* 高速档缺线降速参考 (10.0 圈/秒) */
    MYGO_DEFAULT_TURN_BASE_MRPS = 12000,  /* 高速档弯道基准轮速 (12.0 圈/秒) */
    MYGO_VISION_INTERVAL_MS = 12,         /* 高速档视觉决策最小间隔 (ms) */
    MYGO_CONTROL_PERIOD_MS = 2            /* 高速档 500 Hz 控制与惯导积分周期 (ms) */
};
#else
enum {
    MYGO_DEFAULT_STRAIGHT_MRPS = 8000,    /* 低速档默认安全巡航轮速 (8.0 圈/秒) */
    MYGO_DEFAULT_MAX_WHEEL_MRPS = 9600,   /* 低速档单轮目标轮速上限 (9.6 圈/秒) */
    MYGO_DEFAULT_APPROACH_MRPS = 3000,    /* 低速档入弯逼近参考轮速 (3.0 圈/秒) */
    MYGO_DEFAULT_GAP_MRPS = 2100,         /* 低速档缺线降速参考 (2.1 圈/秒) */
    MYGO_DEFAULT_TURN_BASE_MRPS = 2350,   /* 低速档弯道基准轮速 (2.35 圈/秒) */
    MYGO_VISION_INTERVAL_MS = 55,         /* 低速档视觉决策最小间隔 (ms) */
    MYGO_CONTROL_PERIOD_MS = 5            /* 低速档 200 Hz 控制与惯导积分周期 (ms) */
};
#endif

/* ==================== 编码器定标与闭环节拍 ==================== */
/* 前进方向左右编码器增量均为正；共用归一化里程统一折算到右轮计数基准 */
enum {
    LEFT_COUNTS_PER_REV = 4002,                                     /* 左轮每圈实测编码器计数 */
    RIGHT_COUNTS_PER_REV = 4209,                                    /* 右轮每圈实测编码器计数 */
    WHEEL_PERIOD_MS = MYGO_CONTROL_PERIOD_MS,                       /* 控制与陀螺仪更新周期 (ms) */
    ODOMETRY_CPR_DELTA = RIGHT_COUNTS_PER_REV - LEFT_COUNTS_PER_REV /* 左右轮单圈计数差 (207) */
};

/* ==================== 运行时速度与加减速档位结构 ==================== */
typedef struct {
    int cruise_mrps;         /* 直道最高巡航转速 (mrps) */
    int max_wheel_mrps;      /* 单轮速度限幅上限 (mrps) */
    int approach_mrps;       /* 入弯逼近转速 (mrps) */
    int turn_mrps;           /* 弯内基准前进转速 (mrps) */
    int accel_rps2;          /* 目标加速斜率上限 (rev/s^2) */
    int decel_rps2;          /* 目标制动斜率上限 (rev/s^2) */
    int feed_div;            /* 前馈分母 */
    int pair_limit_wide;     /* 非稳态直道双轮和限幅 (mrps) */
    int pair_limit_narrow;   /* 大偏差直道双轮和限幅 (mrps) */
    int error_clamp_pos;     /* 速度正误差限幅 (mrps) */
    int error_clamp_neg;     /* 速度负误差限幅 (mrps) */
    int kp2_gain;            /* 双 PD 转向二次非线性项系数 */
    int vision_interval_ms;  /* 视觉决策间隔 (ms) */
} SpeedProfile;

/* 返回 8 圈/秒安全低速档动力学配置 */
static inline SpeedProfile mygo_low_speed_profile(void)
{
    SpeedProfile p = {
        8000, 9600, 3000, 2350,
        6, 16, 115, 6000, 4200, 6000, -10000,
        0, 55
    };
    return p;
}

/* 返回 40 圈/秒高速机动档动力学配置 */
static inline SpeedProfile mygo_high_speed_profile(void)
{
    SpeedProfile p = {
        40000, 48000, 14000, 12000,
        35, 55, 215, 28000, 18000, 20000, -25000,
        18, 12
    };
    return p;
}

/* 获取当前编译开关 MYGO_HIGH_SPEED_MODE 对应的激活速度档位 */
static inline SpeedProfile mygo_active_speed_profile(void)
{
#if MYGO_HIGH_SPEED_MODE
    return mygo_high_speed_profile();
#else
    return mygo_low_speed_profile();
#endif
}

/* 计算从 cur_mrps 减速到 target_mrps 所需的物理制动编码器计数 d = (v^2 - vt^2) / (2*a) */
static inline int mygo_braking_counts(int cur_mrps, int target_mrps, int decel_rps2)
{
    if (cur_mrps <= target_mrps || decel_rps2 <= 0) {
        return 0;
    }
    long long v2 = (long long)cur_mrps * cur_mrps;
    long long vt2 = (long long)target_mrps * target_mrps;
    long long num = (v2 - vt2) * (long long)RIGHT_COUNTS_PER_REV;
    long long den = 2LL * (long long)decel_rps2 * 1000000LL;
    return (int)((num + den / 2) / den);
}

#endif
