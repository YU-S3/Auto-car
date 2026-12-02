/**
 * @file pose_history.h
 * @brief Timestamped ring buffer for camera-exposure pose alignment and wrapping angle helpers.
 */
#ifndef MYGO_POSE_HISTORY_H
#define MYGO_POSE_HISTORY_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

enum { POSE_HISTORY_CAPACITY = 96 };

typedef struct {
    uint32_t ms;
    int odo, heading_mdeg;
    float x_mm, y_mm;
} PoseSample;

typedef struct {
    uint32_t head, count;
    float x_mm, y_mm;
    PoseSample ring[POSE_HISTORY_CAPACITY];
} PoseHistory;

static inline int pose_wrap_mdeg(int angle)
{
    angle %= 360000;
    if (angle > 180000) angle -= 360000;
    if (angle < -180000) angle += 360000;
    return angle;
}

static inline float pose_radians(int mdeg)
{
    return (float)mdeg * (3.14159265f / 180000.f);
}

static inline int pose_mdeg(float rad)
{
    return (int)lroundf(rad * (180000.f / 3.14159265f));
}

static inline void pose_history_reset(PoseHistory *h)
{
    h->head = 0u;
    h->count = 0u;
    h->x_mm = 0.f;
    h->y_mm = 0.f;
}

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
