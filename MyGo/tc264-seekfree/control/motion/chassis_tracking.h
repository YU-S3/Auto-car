#ifndef MYGO_CHASSIS_TRACKING_H
#define MYGO_CHASSIS_TRACKING_H

#include <math.h>
#include "../common/vehicle_model.h"

/* 差速内轮降速权重与横摆控制器参数 */
#define CHASSIS_ALLOC_SYMMETRIC    0.0f
#define CHASSIS_ALLOC_CORNER_ASYM  0.6f
#define CHASSIS_YAW_CORR_GAIN      0.6f
#define CHASSIS_YAW_CORR_MAX_RAD_S 1.5707963f

typedef struct {
    float left;   /* m/s */
    float right;  /* m/s */
} ChassisWheelGoals;

/* 纵向速度整形与连续直/弯横摆状态：严格位于差速分配上游，禁止下游反馈回写 */
typedef struct {
    float shaped_mean_mps;
    float turn_weight;
    float yaw_i;
} ChassisTracker;

typedef struct {
    float target_mean_mps;
    float yaw_ref_rad_s;
    float yaw_meas_rad_s;
    float wheel_max_mps;
    float accel_mps2;
    float brake_mps2;
    float dt_s;
    float asym_weight;
    int turning;
    int braking_to_stop;
    int allow_reverse;
    float ground_scale;
    float fan_duty;
} ChassisTrackInput;

static inline void chassis_tracking_reset(ChassisTracker *tracker)
{
    if (tracker) *tracker = (ChassisTracker){0};
}

/* 纵向均速整形：加速受 accel_mps2 * dt_s 斜坡限制，减速与停车立即生效不滞后 */
static inline float chassis_tracking_shape_speed(ChassisTracker *tracker,
                                                 float target_mean_mps,
                                                 float max_mean_mps,
                                                 float accel_mps2,
                                                 float dt_s)
{
    if (!tracker || !(target_mean_mps > 0.f) || !(max_mean_mps > 0.f) ||
        !isfinite(target_mean_mps) || !isfinite(max_mean_mps)) {
        if (tracker) tracker->shaped_mean_mps = 0.f;
        return 0.f;
    }

    const float target = fminf(target_mean_mps, max_mean_mps);
    if (target <= tracker->shaped_mean_mps) {
        tracker->shaped_mean_mps = target;
    } else if (dt_s > 0.f && isfinite(dt_s) && accel_mps2 > 0.f && isfinite(accel_mps2)) {
        tracker->shaped_mean_mps = fminf(target, tracker->shaped_mean_mps + accel_mps2 * dt_s);
    }
    return tracker->shaped_mean_mps;
}

/* diff_mps is half the right-minus-left speed. Keep its feasible magnitude
 * before reducing mean speed to meet the wheel limit. A stopped chassis
 * requests zero on both wheels. */
static inline ChassisWheelGoals chassis_tracking_allocate_weighted(float mean_mps,
                                                                   float diff_mps,
                                                                   float wheel_max_mps,
                                                                   float asym_weight)
{
    if (!(mean_mps > 0.f) || !(wheel_max_mps > 0.f) ||
        !isfinite(mean_mps) || !isfinite(diff_mps) || !isfinite(wheel_max_mps)) {
        return (ChassisWheelGoals){0};
    }

    const float w = isfinite(asym_weight) ? fmaxf(0.f, fminf(asym_weight, CHASSIS_ALLOC_CORNER_ASYM)) : 0.f;
    const float diff_cap = fminf(mean_mps, .5f * wheel_max_mps);
    const float diff = fmaxf(-diff_cap, fminf(diff_mps, diff_cap));
    const float abs_diff = fabsf(diff);
    /* Take (0.5 + 0.5*w) of differential demand from the inner wheel when headroom permits. */
    const float asym_mean = mean_mps - w * abs_diff;
    const float mean = fmaxf(abs_diff, fminf(asym_mean, wheel_max_mps - abs_diff));
    return (ChassisWheelGoals){mean - diff, mean + diff};
}

static inline ChassisWheelGoals chassis_tracking_allocate(float mean_mps,
                                                          float diff_mps,
                                                          float wheel_max_mps)
{
    return chassis_tracking_allocate_weighted(mean_mps, diff_mps, wheel_max_mps, CHASSIS_ALLOC_CORNER_ASYM);
}

/* 单向动力学前向管线：摩擦圆纵向斜坡 -> 连续直弯横摆 PI -> 差速可行域分配（无回写） */
static inline ChassisWheelGoals chassis_tracking_step(ChassisTracker *tracker,
                                                      const ChassisTrackInput *in)
{
    if (!tracker || !in || !(in->target_mean_mps > 0.f) || !(in->wheel_max_mps > 0.f) ||
        !isfinite(in->target_mean_mps) || !isfinite(in->wheel_max_mps)) {
        chassis_tracking_reset(tracker);
        return (ChassisWheelGoals){0};
    }

    const float dt = (in->dt_s > 0.f && isfinite(in->dt_s)) ? in->dt_s : 0.f;
    const float ground_scale = (in->ground_scale > 0.f && isfinite(in->ground_scale)) ? in->ground_scale : 1.0f;
    const float yaw_ref = isfinite(in->yaw_ref_rad_s) ? in->yaw_ref_rad_s : 0.f;
    const float yaw_meas = isfinite(in->yaw_meas_rad_s) ? in->yaw_meas_rad_s : yaw_ref;

    const float accel_lim = (in->accel_mps2 > 0.f && isfinite(in->accel_mps2)) ? in->accel_mps2 : car_model.accel;
    const float brake_lim = (in->brake_mps2 > 0.f && isfinite(in->brake_mps2)) ? in->brake_mps2 : car_model.brake;
    const float fan = (in->fan_duty > 0.f && isfinite(in->fan_duty)) ? in->fan_duty : .001f * MYGO_FAN_PERMILLE;
    const float limit = in->target_mean_mps >= tracker->shaped_mean_mps ? accel_lim : brake_lim;
    /* Braking must retain authority even when lateral demand saturates. */
    const float longitudinal = vm_longitudinal_at(tracker->shaped_mean_mps, yaw_meas, limit, fan);
    const float step = dt * (in->target_mean_mps < tracker->shaped_mean_mps
        ? fmaxf(longitudinal, .5f * brake_lim) : longitudinal);
    tracker->shaped_mean_mps = fminf(in->wheel_max_mps,
        fmaxf(0.f, tracker->shaped_mean_mps + vm_bound(in->target_mean_mps - tracker->shaped_mean_mps, -step, step)));

    const float error = yaw_ref - yaw_meas;
    /* 18 ms 连续调度直道/弯道横摆权限，搭配抗饱和横摆积分 */
    tracker->turn_weight += ((in->turning ? 1.f : 0.f) - tracker->turn_weight) * dt / (.018f + dt);
    const float authority = 1.f + 9.f * (1.f - tracker->turn_weight);
    const float integral = vm_bound(tracker->yaw_i + 5.f * error * dt, -3.f, 3.f);
    const float corrected = yaw_ref + .85f * authority * error + integral;
    const float forward = tracker->shaped_mean_mps / ground_scale;
    const int allow_reverse = in->allow_reverse && !in->braking_to_stop;
    float side_limit = allow_reverse ? in->wheel_max_mps : 0.5f * in->wheel_max_mps;
    /* Parking gives longitudinal braking priority. Keep both wheel targets forward
     * and reduce yaw demand with the commanded mean as it approaches zero. */
    if (in->braking_to_stop) {
        side_limit = fminf(forward, fmaxf(0.f, in->wheel_max_mps - forward));
    }
    const float delta = vm_bound(car_model.half_track * corrected, -side_limit, side_limit);
    if (fabsf(car_model.half_track * corrected) <= side_limit || corrected * error < 0.f) {
        tracker->yaw_i = integral;
    }

    const float asym_w = isfinite(in->asym_weight) ? fmaxf(0.f, fminf(in->asym_weight, CHASSIS_ALLOC_CORNER_ASYM)) : 0.f;
    const float raw_mean = in->braking_to_stop ? forward : forward - asym_w * fabsf(delta);
    const float max_mean = in->wheel_max_mps - fabsf(delta);
    const float min_mean = allow_reverse ? -max_mean : fabsf(delta);
    const float mean = fmaxf(min_mean, fminf(raw_mean, max_mean));
    return (ChassisWheelGoals){mean - delta, mean + delta};
}

#endif
