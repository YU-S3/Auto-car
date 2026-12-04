#ifndef MYGO_VEHICLE_MODEL_H
#define MYGO_VEHICLE_MODEL_H

#include <math.h>
#include <stdint.h>
#include "course_dynamics.h"
#include "outer_lap_params.h"

#ifndef MYGO_FAN_PERMILLE
#define MYGO_FAN_PERMILLE 350
#endif
#ifndef MYGO_PWM_LIMIT
#define MYGO_PWM_LIMIT 750
#endif
_Static_assert(MYGO_PWM_LIMIT > 0 && MYGO_PWM_LIMIT <= 900, "wheel output range");
_Static_assert(MYGO_FAN_PERMILLE >= 350 && MYGO_FAN_PERMILLE <= 750, "calibrated fan range");

typedef struct {
    float half_track, radius, accel, brake, lateral, yaw_max, yaw_decel, lag;
    float nominal_v, motor_gain[2], motor_tau[2];
    float ground_scale_at_half_fan, ground_scale_slope, lateral_fan_gain, brake_fan_gain;
} VehicleModel;

/* 合并 9ad4274 SI 动力学模型与 1.70 m 手推 / 40 rps 负压实测辨识参数 */
static const VehicleModel car_model = {
#if MYGO_ENABLE_SURVEY_SPRINT
    .half_track = .071f, .radius = .115f, .accel = 20.f, .brake = 14.f,
    .lateral = 10.5f, .yaw_max = 9.7f, .yaw_decel = 90.f, .lag = .030f,
#else
    .half_track = .071f, .radius = .115f, .accel = 5.2f, .brake = 4.6f,
    .lateral = 6.2f, .yaw_max = 9.0f, .yaw_decel = 52.f, .lag = .035f,
#endif
    .nominal_v = 8.3f, .motor_gain = {127.913f, 119.663f}, .motor_tau = {.10405f, .09616f},
    .ground_scale_at_half_fan = .91064772f, .ground_scale_slope = -.40838449f,
    .lateral_fan_gain = 4.0f, .brake_fan_gain = 6.0f
};

/* Historical 1.70 m push calibration. The route ABI uses right-equivalent counts. */
static inline float vehicle_model_metres_per_count(int wheel)
{
    return wheel == 0 ? COURSE_LEFT_M_PER_COUNT : COURSE_RIGHT_M_PER_COUNT;
}

static inline float vehicle_model_metres_per_rev(int wheel)
{
    return vehicle_model_metres_per_count(wheel) * (wheel == 0 ? LEFT_COUNTS_PER_REV : RIGHT_COUNTS_PER_REV);
}

static inline float vehicle_model_centre_m(int left, int right)
{
    return 0.5f * (left * vehicle_model_metres_per_count(0) + right * vehicle_model_metres_per_count(1));
}

static inline int vehicle_model_route_odo(int left, int right)
{
    return (int)lroundf(vehicle_model_centre_m(left, right) / vehicle_model_metres_per_count(1));
}

static inline int vehicle_model_odo_delta_mm(int odo, int origin)
{
    return (int)lroundf((float)((int64_t)odo - origin) * (1000.f * vehicle_model_metres_per_count(1)));
}

static inline int vehicle_model_odo_mm(int odo)
{
    return vehicle_model_odo_delta_mm(odo, 0);
}

/* Physical millimetres to the legacy right-equivalent route counter. */
static inline int mygo_mm_to_counts(int mm)
{
    return (int)lroundf((float)mm / (1000.f * vehicle_model_metres_per_count(1)));
}

static inline float vehicle_model_wheel_mps(int wheel, int mrps)
{
    return 0.001f * mrps * vehicle_model_metres_per_rev(wheel);
}

static inline int vehicle_model_wheel_mrps(int wheel, float mps)
{
    return (int)lroundf(1000.f * mps / vehicle_model_metres_per_rev(wheel));
}

static inline float vehicle_model_nominal_mps(int mrps)
{
    return 0.5f * (vehicle_model_wheel_mps(0, mrps) + vehicle_model_wheel_mps(1, mrps));
}

/* ==================== 9ad4274 物理约束、地面滑移与纯跟踪辅助原语 ==================== */

static inline float vm_bound(float x, float lo, float hi)
{
    return fminf(hi, fmaxf(lo, x));
}

static inline float vm_roll(int side)
{
    return vehicle_model_metres_per_rev(side ? 1 : 0);
}

static inline float vm_ground_scale(float fan)
{
    return car_model.ground_scale_at_half_fan +
           car_model.ground_scale_slope * (vm_bound(fan, .35f, .75f) - .50f);
}

static inline float vm_lateral_limit_at(float fan)
{
    return car_model.lateral + car_model.lateral_fan_gain * fmaxf(0.f, fan * fan - .35f * .35f);
}

static inline float vm_brake_limit_at(float fan)
{
    return car_model.brake + car_model.brake_fan_gain * fmaxf(0.f, fan * fan - .35f * .35f);
}

static inline float vm_turn_speed_at(float fan)
{
    return fminf(sqrtf(vm_lateral_limit_at(fan) * car_model.radius),
                 car_model.yaw_max * car_model.radius);
}

static inline float vm_brake_envelope_at(float remaining, float current, float end, float image_age, float fan)
{
    const float room = fmaxf(0.f, remaining - fmaxf(current, 0.f) * (car_model.lag + image_age));
    return sqrtf(end * end + 2.f * vm_brake_limit_at(fan) * room);
}

static inline float vm_longitudinal_at(float v, float yaw, float limit, float fan)
{
    const float used = vm_bound(fabsf(v * yaw) / vm_lateral_limit_at(fan), 0.f, 1.f);
    return limit * sqrtf(1.f - used * used);
}

static inline float vm_lateral_limit(void)
{
    return vm_lateral_limit_at(.001f * MYGO_FAN_PERMILLE);
}

static inline float vm_turn_speed(void)
{
    return vm_turn_speed_at(.001f * MYGO_FAN_PERMILLE);
}

static inline float vm_brake_envelope(float remaining, float current, float end, float image_age)
{
    return vm_brake_envelope_at(remaining, current, end, image_age, .001f * MYGO_FAN_PERMILLE);
}

static inline float vm_longitudinal(float v, float yaw, float limit)
{
    return vm_longitudinal_at(v, yaw, limit, .001f * MYGO_FAN_PERMILLE);
}

static inline float vm_error_speed_cap(float lateral_err_m, float heading_err_rad,
                                       float min_mps, float max_mps)
{
    if (max_mps <= min_mps) return max_mps;
    const float entry_m = MYGO_ENABLE_SURVEY_SPRINT ? .018f : .012f;
    const float full_m = MYGO_ENABLE_SURVEY_SPRINT ? .055f : .048f;
    const float t_lat = vm_bound((fabsf(lateral_err_m) - entry_m) / (full_m - entry_m), 0.f, 1.f);
    const float t_hdg = vm_bound((fabsf(heading_err_rad) - 0.12f) / (0.42f - 0.12f), 0.f, 1.f);
    const float t = fmaxf(t_lat, t_hdg);
    return max_mps - t * (max_mps - min_mps);
}

static inline float vm_line_yaw_at(float v, float near_left, float tangent, float near_range, float fan)
{
    v = fmaxf(.35f, fabsf(v));
    const float ahead = .10f + (MYGO_ENABLE_SURVEY_SPRINT ? .095f : .04f) * v;
    const float at_axle = near_left - near_range * tanf(tangent);
    const float error = copysignf(fmaxf(0.f, fabsf(at_axle) - .002f), at_axle);
    const float omega = v * (2.f * error / (ahead * ahead) + 2.f * sinf(tangent) / ahead);
    const float cap = fminf(car_model.yaw_max, vm_lateral_limit_at(fan) / v);
    return vm_bound(omega, -cap, cap);
}

static inline float vm_line_yaw(float v, float near_left, float tangent, float near_range)
{
    return vm_line_yaw_at(v, near_left, tangent, near_range, .001f * MYGO_FAN_PERMILLE);
}

#endif
