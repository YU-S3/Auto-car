/**
 * @file wheel_speed.h
 * @brief 双轮目标转速整形、轮间差速平衡与单轮 PI 闭环占空比输出接口。
 *
 * 物理量单位：占空比为千分比 (permille, 上限 RUN_DUTY_LIMIT=750‰)，
 * 速度为千分之一轮转/秒 (mrps)，时间间隔 dt 为毫秒 (ms)。
 */
#ifndef MYGO_WHEEL_SPEED_H
#define MYGO_WHEEL_SPEED_H

#include "outer_lap_params.h"
#include "vision.h"

/* 单轮速度闭环状态 */
typedef struct {
    int position;    /* 上次采样编码器硬件计数值（用于计算增量） */
    int speed;       /* 一阶低通滤波后的实测轮速 (mrps) */
    int integral;    /* 速度误差积分项（缩放因子 12000） */
    int duty;        /* 当前输出 PWM 占空比 (0..RUN_DUTY_LIMIT ‰) */
    int sign;        /* 当前目标方向 (+1/0/-1) */
    int sign_ms;     /* 同方向持续运行时间 (ms) */
    int stall_ms;    /* 高占空比下持续低速堵转计时 (ms) */
    int deficit_ms;  /* 实测速度持续低于目标 2/3 的欠速计时 (ms) */
} WheelLoop;

/* 轮驱输出与起转补偿参数（750‰ 上限及 35% 负压下的实测起转门槛） */
enum {
    RUN_DUTY_LIMIT = 750,   /* 轮驱 PWM 最大占空比 (75%) */
    DEFICIT_LOG_MS = 100,   /* 记录欠速辅助日志的阈值时间 (ms) */
    LEFT_BREAKAWAY = 110,   /* 左轮直道起转基准补偿 (‰) */
    RIGHT_BREAKAWAY = 135,  /* 右轮直道起转基准补偿 (‰) */
    OUTER_BREAKAWAY = 150   /* 左转弯道外侧（右轮）起转补偿 (‰) */
};

/* 判断时间戳 completed 是否在 checked 的 limit 容限内（支持 32 位无符号回卷） */
int sample_is_fresh(unsigned completed, unsigned checked, unsigned limit);

/* 计算左右轮转速误差不平衡度，输出 [-6, +6]‰ 的小幅交叉微调量 */
int wheel_balance(const WheelLoop wheel[2], const int goal[2]);

/* Keep the numbered allocator's encoder and direction state current without running a second PI. */
void wheel_observe(WheelLoop *w, int steps, int cpr, int dt);
void wheel_record_target(WheelLoop *w, int goal, int dt);
/* Run PI with the velocity estimate already updated this control tick. */
int wheel_effort_observed(WheelLoop *w, int goal, int dt, int trim, int breakaway, int *requested);

/* 更新单轮滤波转速并运行带前馈、积分抗饱和与正向斜率限幅的 PI 闭环，返回占空比 (‰) */
int speed_update(WheelLoop *w, int goal, int steps, int cpr, int dt, int trim,
                 int breakaway, int *requested);

/* 支持指定速度档位 (低速安全档 / >=40 圈/秒高速档) 的单轮速度闭环接口 */
int speed_update_profiled(WheelLoop *w, int goal, int steps, int cpr, int dt,
                          int trim, int breakaway, const SpeedProfile *prof,
                          int *requested);

/* 根据视觉稳定性与偏航角速度限制直道总速上限，并按当前档位斜率对称限制左右轮目标步进 */
void shape_wheel_targets(int goal[2], const int last[2], int dt, int follow,
                         RouteView v, int yaw, int *settle_ms);

/* 支持指定速度档位的双轮目标转速整形接口 */
void shape_wheel_targets_profiled(int goal[2], const int last[2], int dt, int follow,
                                  RouteView v, int yaw, const SpeedProfile *prof,
                                  int *settle_ms);

#endif
