#ifndef MYGO_CHASSIS_TRACKING_H
#define MYGO_CHASSIS_TRACKING_H

#include <math.h>

typedef struct {
    float left;   /* m/s */
    float right;  /* m/s */
} ChassisWheelGoals;

/* diff_mps is half the right-minus-left speed. Keep its feasible magnitude
 * before reducing mean speed to meet the wheel limit. A stopped chassis
 * requests zero on both wheels. */
static inline ChassisWheelGoals chassis_tracking_allocate(float mean_mps,
                                                          float diff_mps,
                                                          float wheel_max_mps)
{
    if (!(mean_mps > 0.f) || !(wheel_max_mps > 0.f) ||
        !isfinite(mean_mps) || !isfinite(diff_mps) || !isfinite(wheel_max_mps)) {
        return (ChassisWheelGoals){0};
    }

    const float diff_cap = fminf(mean_mps, .5f * wheel_max_mps);
    const float diff = fmaxf(-diff_cap, fminf(diff_mps, diff_cap));
    const float abs_diff = fabsf(diff);
    /* Take 80% of differential demand from the inner wheel and 20% onto the
     * outer wheel when headroom permits, reducing common speed into corners. */
    const float asym_mean = mean_mps - .6f * abs_diff;
    const float mean = fmaxf(abs_diff, fminf(asym_mean, wheel_max_mps - abs_diff));
    return (ChassisWheelGoals){mean - diff, mean + diff};
}

#endif
