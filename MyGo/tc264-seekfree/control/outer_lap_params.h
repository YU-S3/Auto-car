/**
 * @file outer_lap_params.h
 * @brief 外圈赛道实测标定参数、双速度档位 (低速安全档 / >=40 圈/秒高速档) 及物理制动距离计算。
 *
 * 参数来源：2026-11-27 实车快照 tc264-outer-lap-cruise-8-1 及 11-29 仿真/高速机电标定。
 * 调参说明：
 *   - 默认 MYGO_HIGH_SPEED_MODE = 0（保留 8 圈/秒安全低速档）；
 *   - 编译期传入 -DMYGO_HIGH_SPEED_MODE=1 可切换至 >=40 圈/秒高速机动档；
 *   - 任意参数修改前需同步记录车体编号、场地摩擦、电池电压与风机占空比。
 */
#ifndef MYGO_OUTER_LAP_PARAMS_H
#define MYGO_OUTER_LAP_PARAMS_H

/* ==================== 高速机动编译模式开关 ==================== */
#ifndef MYGO_HIGH_SPEED_MODE
#define MYGO_HIGH_SPEED_MODE 0
#endif

#if MYGO_HIGH_SPEED_MODE
enum {
    MYGO_DEFAULT_STRAIGHT_MRPS = 40000,   /* 40.0 圈/秒直道巡航 */
    MYGO_DEFAULT_MAX_WHEEL_MRPS = 48000,  /* 48.0 圈/秒单轮上限 */
    MYGO_DEFAULT_APPROACH_MRPS = 14000,   /* 14.0 圈/秒入弯逼近 */
    MYGO_DEFAULT_GAP_MRPS = 10000,        /* 10.0 圈/秒缺线降速 */
    MYGO_DEFAULT_TURN_BASE_MRPS = 12000,  /* 12.0 圈/秒弯道基准轮速 */
    MYGO_VISION_INTERVAL_MS = 12,         /* 适配 60..100 fps 相机节拍 */
    MYGO_CONTROL_PERIOD_MS = 2,           /* 高速档 500 Hz 控制/惯导节拍 */
    MYGO_PIVOT_MAX_YAW_CDPS = 28000,      /* 高速弯道目标角速度上限 (280°/s) */
    MYGO_PIVOT_TURN_DIFF_LIMIT = 20000,   /* 高速弯道最大允许左右轮差（解决 fastcam 误报 fault=6） */
    MYGO_PIVOT_INNER_MIN_MRPS = 1200      /* 高速弯内侧轮正转下限，紧凑过弯同时防止反转打滑 */
};
#else
enum {
    MYGO_DEFAULT_STRAIGHT_MRPS = 8000,    /* 8.0 圈/秒默认安全巡航 */
    MYGO_DEFAULT_MAX_WHEEL_MRPS = 9600,   /* 9.6 圈/秒默认单轮上限 */
    MYGO_DEFAULT_APPROACH_MRPS = 3000,    /* 3.0 圈/秒默认入弯逼近 */
    MYGO_DEFAULT_GAP_MRPS = 2100,         /* 2.1 圈/秒默认缺线降速 */
    MYGO_DEFAULT_TURN_BASE_MRPS = 2350,   /* 2.35 圈/秒默认弯道基准 */
    MYGO_VISION_INTERVAL_MS = 55,         /* 默认 55 ms 决策节拍 */
    MYGO_CONTROL_PERIOD_MS = 5,           /* 低速档 200 Hz 控制/惯导节拍 */
    MYGO_PIVOT_MAX_YAW_CDPS = 18000,      /* 低速弯道目标角速度上限 (180°/s) */
    MYGO_PIVOT_TURN_DIFF_LIMIT = 15000,   /* 低速弯道最大允许左右轮差 */
    MYGO_PIVOT_INNER_MIN_MRPS = 250       /* 低速弯内侧轮正转下限，缩小转弯半径 */
};
#endif

/* ==================== 转弯惯导出弯与直道航向护栏常量 ==================== */
enum {
    MYGO_PIVOT_EXIT_ANGLE_MDEG = 82000,   /* 弯内转角达到 82° 且角速度可控即由 IMU 触发出弯 */
    MYGO_EXIT_FAR_LOCK_MS = 320,          /* 出弯后远端寻线 + 正交航向强锁定时间窗 (ms) */
    MYGO_EXIT_FAR_LOCK_MM = 250,          /* 出弯后远端寻线锁定最大物理行程 (mm) */
    MYGO_STRAIGHT_IMU_GUARD_MDEG = 15000  /* 直道允许视觉相对正交标准航向偏离上限 (15°) */
};

/* ==================== 编码器定标与闭环节拍 ==================== */
/* 前进方向左右编码器增量均为正；里程换算统一归一化到右轮计数基准。 */
enum {
    LEFT_COUNTS_PER_REV = 4002,   /* 左轮单圈编码器计数（实测值） */
    RIGHT_COUNTS_PER_REV = 4209,  /* 右轮单圈编码器计数（实测值） */
    WHEEL_PERIOD_MS = MYGO_CONTROL_PERIOD_MS, /* 轮速闭环与陀螺仪更新周期 (ms) */
    ODOMETRY_CPR_DELTA = RIGHT_COUNTS_PER_REV - LEFT_COUNTS_PER_REV /* 左右轮单圈计数差 (207) */
};

/* ==================== 第二弯预减速窗口 ==================== */
/* 实车在第一弯出口后约 22.67 转处出现过断线，此处仅用于在 18~26 转区间触发提前降速，
 * 真正进入弯道仍必须等待视觉检测到有效拐角。 */
enum { SECOND_BEND_MIN_REV = 18, SECOND_BEND_MAX_REV = 26 };

/* 外圈高速档 PC 标定。距离以车轴中心和校正后的相机地面投影为准。 */
enum {
    OUTER_APPROACH_CAP_MRPS = 6500,
    OUTER_TURN_LEAD_MM = 115,
    OUTER_BRAKING_RPS2 = 32,
    OUTER_FAST_FRAME_MS = 25,
    OUTER_FRAME_TRAVEL_MM = 35,
    OUTER_CLEAR_FRAME_TRAVEL_MM = 65
};

/* ==================== 入弯逼近距离标定 ==================== */
/* 根据检测到直角拐角时的行号 elbow_y 计算仍需直行逼近的编码器计数（左右均值）。
 * 基准点为第 66 行：cruise-8-1 在旧版 11991-3200 基础上缩短为 6391-600-2053（减半圈）。 */
enum {
    APPROACH_REFERENCE_ROW = 66,          /* 标定参考行号（96×120 图像坐标系，0 在顶、119 在底） */
    APPROACH_COUNTS_AT_REFERENCE = 6391,  /* 参考行号对应的基础逼近计数 */
    APPROACH_COUNTS_PER_ROW = 140,        /* elbow_y 每下移 1 行（更靠近车头）减少的计数 */
    APPROACH_MIN_COUNTS = 1400,           /* 逼近计数下限（制动扣除前） */
    APPROACH_MAX_COUNTS = 7100,           /* 逼近计数上限（制动扣除前） */
    APPROACH_BRAKE_COUNTS = 600,          /* 制动提前扣除量 */
    APPROACH_HALF_REV_COUNTS = 2053       /* 半圈轮转扣除量：(4002 + 4209) / 4 向上取整 */
};

/* ==================== 运行时速度与加减速档位结构 ==================== */
typedef struct {
    int cruise_mrps;         /* 直道最高巡航转速 (mrps) */
    int max_wheel_mrps;      /* 单轮速度限幅上限 (mrps) */
    int approach_mrps;       /* 入弯逼近转速 (mrps) */
    int turn_mrps;           /* 弯内基准前进转速 (mrps) */
    int accel_rps2;          /* 目标加速斜率上限 (rev/s^2) */
    int decel_rps2;          /* 目标制动斜率上限 (rev/s^2) */
    int feed_div;            /* 前馈分母: duty_feed = 52 + target / feed_div */
    int pair_limit_wide;     /* 非稳态直道双轮和限幅 (mrps) */
    int pair_limit_narrow;   /* 大偏差直道双轮和限幅 (mrps) */
    int error_clamp_pos;     /* 速度正误差限幅 (mrps) */
    int error_clamp_neg;     /* 速度负误差限幅 (mrps) */
    int kp2_gain;            /* 双 PD 转向二次非线性项系数 */
    int vision_interval_ms;  /* 视觉决策间隔 (ms) */
} SpeedProfile;

static inline SpeedProfile mygo_low_speed_profile(void)
{
    SpeedProfile p = {
        8000, 9600, 3000, 2350,
        6, 16, 115, 6000, 4200, 6000, -10000,
        0, 55
    };
    return p;
}

static inline SpeedProfile mygo_high_speed_profile(void)
{
    SpeedProfile p = {
        40000, 48000, 14000, 12000,
        35, 55, 215, 28000, 18000, 20000, -25000,
        18, 12
    };
    return p;
}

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
