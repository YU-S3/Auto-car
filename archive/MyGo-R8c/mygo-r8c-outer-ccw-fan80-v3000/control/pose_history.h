/**
 * @file pose_history.h
 * @brief 用于相机曝光时刻位姿对齐的 96 槽时间戳环形缓冲及角度环绕辅助原语。
 */
#ifndef MYGO_POSE_HISTORY_H
#define MYGO_POSE_HISTORY_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

enum { POSE_HISTORY_CAPACITY = 96 };

/* 单个带时间戳的平面位姿样本 */
typedef struct {
    uint32_t ms;          /* 采样时刻 (ms) */
    int odo;              /* 右轮基准归一化累计里程（计数） */
    int heading_mdeg;     /* 惯导累计航向角 (mdeg) */
    float x_mm, y_mm;     /* 平面积分坐标 (mm) */
} PoseSample;

/* 时序位姿环与平面积分状态 */
typedef struct {
    uint32_t head, count; /* 下一次写入槽位索引、有效样本计数 */
    float x_mm, y_mm;     /* 当前累计平面积分坐标 (mm) */
    PoseSample ring[POSE_HISTORY_CAPACITY];
} PoseHistory;

/* 将任意角度环绕至 [-180000, +180000] mdeg 区间 */
static inline int pose_wrap_mdeg(int angle)
{
    angle %= 360000;
    if (angle > 180000) angle -= 360000;
    if (angle < -180000) angle += 360000;
    return angle;
}

/* 将毫度 (mdeg) 转换为弧度 (rad) */
static inline float pose_radians(int mdeg)
{
    return (float)mdeg * (3.14159265f / 180000.f);
}

/* 将弧度 (rad) 四舍五入转换为毫度 (mdeg) */
static inline int pose_mdeg(float rad)
{
    return (int)lroundf(rad * (180000.f / 3.14159265f));
}

/* 清空历史位姿环并归零平面坐标积分 */
static inline void pose_history_reset(PoseHistory *h)
{
    h->head = 0u;
    h->count = 0u;
    h->x_mm = 0.f;
    h->y_mm = 0.f;
}

/* 按当前控制周期编码器总里程与航向增量推算平面位姿并写入环形缓冲 */
static inline void pose_history_record(PoseHistory *h, uint32_t now_ms,
                                       int odo, int heading_mdeg, float counts_to_mm)
{
    if (h->count) {
        const PoseSample *last = &h->ring[(h->head + POSE_HISTORY_CAPACITY - 1u) % POSE_HISTORY_CAPACITY];
        const float travel = (float)(odo - last->odo) * counts_to_mm;
        const float direction = pose_radians(
            pose_wrap_mdeg(last->heading_mdeg + pose_wrap_mdeg(heading_mdeg - last->heading_mdeg) / 2));
        h->x_mm += travel * cosf(direction);
        h->y_mm += travel * sinf(direction);
    }
    h->ring[h->head] = (PoseSample){now_ms, odo, heading_mdeg, h->x_mm, h->y_mm};
    h->head = (h->head + 1u) % POSE_HISTORY_CAPACITY;
    if (h->count < POSE_HISTORY_CAPACITY) h->count++;
}

/* 按指定观测时刻 ms 从环形缓冲中线性插值恢复相机曝光时刻的车体位姿 */
static inline bool pose_history_at(const PoseHistory *h, uint32_t ms,
                                   uint32_t max_forward_gap_ms, PoseSample *out)
{
    const PoseSample *newer = 0;
    unsigned i = h->head;
    for (unsigned n = 0; n < h->count; ++n) {
        i = (i + POSE_HISTORY_CAPACITY - 1u) % POSE_HISTORY_CAPACITY;
        const PoseSample *pose = &h->ring[i];
        if ((int32_t)(ms - pose->ms) >= 0) {
            if (ms == pose->ms) {
                *out = *pose;
                return true;
            }
            if (!newer) {
                if (ms - pose->ms > max_forward_gap_ms) return false;
                *out = *pose;
                return true;
            }
            const uint32_t span = newer->ms - pose->ms;
            if (!span) {
                *out = *pose;
                return true;
            }
            const float u = (float)(ms - pose->ms) / (float)span;
            *out = (PoseSample){
                ms,
                pose->odo + (int)lroundf(u * (float)(newer->odo - pose->odo)),
                pose->heading_mdeg + (int)lroundf(u * (float)pose_wrap_mdeg(newer->heading_mdeg - pose->heading_mdeg)),
                pose->x_mm + u * (newer->x_mm - pose->x_mm),
                pose->y_mm + u * (newer->y_mm - pose->y_mm)
            };
            return true;
        }
        newer = pose;
    }
    return false;
}

#endif
