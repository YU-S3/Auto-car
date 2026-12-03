#ifndef MYGO_SPEED_PROFILE_H
#define MYGO_SPEED_PROFILE_H

#include <stdint.h>

enum {
    SPEED_PROFILE_TURN_MM_S = 650,
    SPEED_PROFILE_STRAIGHT_JUNCTION_MM_S = 450,
    SPEED_PROFILE_TURN_LEAD_MM = 115,
    SPEED_PROFILE_BRAKE_MM_S2 = 2500,
    SPEED_PROFILE_BRAKE_LAG_MS = 60,
    SPEED_PROFILE_MAX_MM_S = 10000,
    SPEED_PROFILE_MAX_ROOM_MM = 3000
};

/* Propagate the endpoint speed backward over usable room. Charge the lag at
 * the larger of the command and measured speeds. A command at or below the
 * endpoint speed asks for no acceleration above that constraint. */
static inline int speed_profile_brake_limit_for_speed_mm_s(int end_speed_mm_s, int room_mm,
                                                          unsigned lag_ms, int measured_mm_s)
{
    int low = end_speed_mm_s;
    if (low < 0) low = 0;
    if (low > SPEED_PROFILE_MAX_MM_S) low = SPEED_PROFILE_MAX_MM_S;
    if (room_mm <= 0) return low;
    if (room_mm > SPEED_PROFILE_MAX_ROOM_MM) room_mm = SPEED_PROFILE_MAX_ROOM_MM;
    if (measured_mm_s < 0) measured_mm_s = 0;

    /* v^2 + 2*a*max(v, measured)*lag/1000 <= end_speed^2 + 2*a*room.
     * Multiply everything by 1000 to keep the comparison exact. */
    const uint64_t brake_budget = (uint64_t)1000 *
        ((uint64_t)low * low + (uint64_t)2 * SPEED_PROFILE_BRAKE_MM_S2 * room_mm);
    const uint64_t lag_cost = (uint64_t)2 * SPEED_PROFILE_BRAKE_MM_S2 * lag_ms;
    if (measured_mm_s > SPEED_PROFILE_MAX_MM_S && lag_cost &&
        (uint64_t)measured_mm_s > brake_budget / lag_cost)
        return low;
    int high = SPEED_PROFILE_MAX_MM_S;
    while (low < high) {
        const int candidate = low + (high - low + 1) / 2;
        const int lag_speed = candidate > measured_mm_s ? candidate : measured_mm_s;
        const uint64_t required = (uint64_t)1000 * candidate * candidate + lag_cost * lag_speed;
        if (required <= brake_budget)
            low = candidate;
        else
            high = candidate - 1;
    }
    return low;
}

static inline int speed_profile_brake_limit_mm_s(int end_speed_mm_s, int room_mm, unsigned lag_ms)
{
    return speed_profile_brake_limit_for_speed_mm_s(end_speed_mm_s, room_mm, lag_ms, 0);
}

#endif
