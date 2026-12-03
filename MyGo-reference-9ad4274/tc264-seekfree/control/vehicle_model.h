/* SI chassis calibration. Encoders measure wheel travel; powered ground travel has
 * a separate scale fitted from overhead video. Positive yaw points left. */
#ifndef MYGO_VEHICLE_MODEL_H
#define MYGO_VEHICLE_MODEL_H
#include <math.h>
#include <stdint.h>

#ifndef MYGO_HIGH_SPEED_MODE
#define MYGO_HIGH_SPEED_MODE 1
#endif
#ifndef MYGO_SPEED_SCALE_PERMILLE
#define MYGO_SPEED_SCALE_PERMILLE 1000
#endif
#ifndef MYGO_FAN_PERMILLE
#define MYGO_FAN_PERMILLE 350
#endif
#ifndef MYGO_PWM_LIMIT
#define MYGO_PWM_LIMIT 750
#endif
_Static_assert(MYGO_PWM_LIMIT > 0 && MYGO_PWM_LIMIT <= 900, "wheel output range");
_Static_assert(MYGO_FAN_PERMILLE >= 350 && MYGO_FAN_PERMILLE <= 750, "calibrated fan range");
_Static_assert(MYGO_SPEED_SCALE_PERMILLE >= 200 && MYGO_SPEED_SCALE_PERMILLE <= 1000, "speed scale");

enum { LEFT_COUNTS_PER_REV = 4002, RIGHT_COUNTS_PER_REV = 4209 };
#define VM_RIGHT_M_PER_COUNT 0.00001860404036f
#define VM_LEFT_M_PER_COUNT  0.00001863830720f
typedef struct {
    float half_track, radius, accel, brake, lateral, yaw_max, yaw_decel, lag;
    float nominal_v, motor_gain[2], motor_tau[2];
    float ground_scale_at_half_fan, ground_scale_slope, lateral_fan_gain;
} VehicleModel;

/* Geometry and motor data from 1.70 m push and field-40rps-powered-fan.
 * Grip and braking bounds are planner settings, not measured tire limits. */
static const VehicleModel car_model = {
    .half_track = .071f, .radius = .115f, .accel = 4.f, .brake = 2.5f,
    .lateral = 5.4f, .yaw_max = 8.2f, .yaw_decel = 44.f, .lag = .035f,
    .nominal_v = 8.3f, .motor_gain = {127.913f,119.663f}, .motor_tau = {.10405f,.09616f},
    .ground_scale_at_half_fan = .91064772f, .ground_scale_slope = -.40838449f,
    .lateral_fan_gain = 0.f /* No independently measured lateral grip curve yet. */
};

static inline float vm_bound(float x, float lo, float hi) { return fminf(hi,fmaxf(lo,x)); }
static inline int vm_travel_mm(int odo, int origin)
{
    return (int)lroundf((float)((int64_t)odo-origin) * (1000.f*VM_RIGHT_M_PER_COUNT));
}
static inline float vm_roll(int side)
{
    return side ? RIGHT_COUNTS_PER_REV * VM_RIGHT_M_PER_COUNT : LEFT_COUNTS_PER_REV * VM_LEFT_M_PER_COUNT;
}
static inline float vm_ground_scale(float fan)
{
    return car_model.ground_scale_at_half_fan + car_model.ground_scale_slope * (vm_bound(fan,.35f,.75f) - .50f);
}
static inline float vm_lateral_limit(void)
{
    float fan = .001f * MYGO_FAN_PERMILLE;
    return car_model.lateral + car_model.lateral_fan_gain * (fan*fan - .35f*.35f);
}
static inline float vm_turn_speed(void)
{
    return fminf(sqrtf(vm_lateral_limit() * car_model.radius),car_model.yaw_max * car_model.radius);
}
static inline float vm_brake_envelope(float remaining, float current, float end, float image_age)
{
    float room = fmaxf(0.f,remaining - fmaxf(current,0.f) * (car_model.lag + image_age));
    return sqrtf(end*end + 2.f * car_model.brake * room);
}
static inline float vm_longitudinal(float v, float yaw, float limit)
{
    float used = vm_bound(fabsf(v*yaw) / vm_lateral_limit(),0.f,1.f);
    return limit * sqrtf(1.f - used*used);
}
static inline float vm_line_yaw(float v, float near_left, float tangent, float near_range)
{
    v = fmaxf(.35f,fabsf(v));
    float ahead = .14f + .06f*v;
    float at_axle = near_left - near_range * tanf(tangent);
    float error = copysignf(fmaxf(0.f,fabsf(at_axle)-.002f),at_axle);
    float omega = v * (2.f*error/(ahead*ahead) + 1.6f*sinf(tangent)/ahead);
    float cap = fminf(car_model.yaw_max,vm_lateral_limit()/v);
    return vm_bound(omega,-cap,cap);
}
#endif
