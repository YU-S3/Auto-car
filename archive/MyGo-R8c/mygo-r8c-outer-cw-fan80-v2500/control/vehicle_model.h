/* SI chassis calibration. Encoders measure wheel travel; powered ground travel has
 * a scale estimated from the measured field stops. Positive yaw points left. */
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
#ifndef MYGO_DEFAULT_MAX_WHEEL_MRPS
#define MYGO_DEFAULT_MAX_WHEEL_MRPS (MYGO_HIGH_SPEED_MODE ? 48000 : 9600)
#endif
/* Two-metre encoder calibration profile. The target is a ceiling;
 * the axle must still fit acceleration and braking within the test length. */
#ifndef MYGO_BLIND_TARGET_MM_S
#define MYGO_BLIND_TARGET_MM_S 600
#endif
enum { VM_BLIND_LENGTH_MM = 2000, VM_BLIND_END_MARGIN_MM = 25, VM_BLIND_CREEP_MM_S = 160 };
_Static_assert(MYGO_BLIND_TARGET_MM_S >= VM_BLIND_CREEP_MM_S, "blind calibration target");
#ifndef MYGO_FAN_PERMILLE
#define MYGO_FAN_PERMILLE 350
#endif
#ifndef MYGO_PWM_LIMIT
#define MYGO_PWM_LIMIT 750
#endif
_Static_assert(MYGO_PWM_LIMIT > 0 && MYGO_PWM_LIMIT <= 900, "wheel output range");
_Static_assert(MYGO_FAN_PERMILLE >= 350 && MYGO_FAN_PERMILLE <= 800, "calibrated fan range");
_Static_assert(MYGO_SPEED_SCALE_PERMILLE >= 200 && MYGO_SPEED_SCALE_PERMILLE <= 1000, "speed scale");

/* Blue board, 60–70% fan. A1/B1–B3 engineering envelope:
 * longitudinal accel/brake 8/9 m/s^2; lateral 22 m/s^2; effective
 * radius about .30 m for a .25 m command (trajectory estimate). */
#define VM_BLUE_ACCEL 8.f
#define VM_BLUE_BRAKE 9.f
#define VM_BLUE_LATERAL 22.f
#define VM_BLUE_EFFECTIVE_RADIUS .30f

#ifndef MYGO_MODEL_RADIUS
#define MYGO_MODEL_RADIUS .180f
#endif
#ifndef MYGO_MODEL_ACCEL
#define MYGO_MODEL_ACCEL 4.f
#endif
#ifndef MYGO_MODEL_BRAKE
#define MYGO_MODEL_BRAKE 2.5f
#endif
#ifndef MYGO_MODEL_LATERAL
#define MYGO_MODEL_LATERAL 5.4f
#endif
#ifndef MYGO_MODEL_YAW_MAX
#define MYGO_MODEL_YAW_MAX 8.2f
#endif
#ifndef MYGO_MODEL_YAW_DECEL
#define MYGO_MODEL_YAW_DECEL 44.f
#endif

enum { LEFT_COUNTS_PER_REV = 4002, RIGHT_COUNTS_PER_REV = 4209 };
#define VM_RIGHT_M_PER_COUNT 0.00001860404036f
#define VM_LEFT_M_PER_COUNT  0.00001863830720f
typedef struct {
    float half_track, radius, accel, brake, lateral, yaw_max, yaw_decel, lag;
    float stop_demand, stop_brake, wheel_accel_limit;
    float low_yaw_start, low_yaw_full, rolling_floor;
    float nominal_v, motor_gain[2], motor_tau[2];
    float ground_scale_at_half_fan, ground_scale_slope, lateral_fan_gain;
} VehicleModel;

/* Geometry and motor data from 1.70 m push and field-40rps-powered-fan.
 * Grip and braking bounds are planner settings, not measured tire limits. */
static const VehicleModel car_model = {
    .half_track = .071f, .radius = MYGO_MODEL_RADIUS, .accel = MYGO_MODEL_ACCEL, .brake = MYGO_MODEL_BRAKE,
    .stop_demand = .01f, .stop_brake = 6.f, .wheel_accel_limit = 22.f,
    .low_yaw_start = .12f, .low_yaw_full = .30f, .rolling_floor = .02f,
    .lateral = MYGO_MODEL_LATERAL, .yaw_max = MYGO_MODEL_YAW_MAX, .yaw_decel = MYGO_MODEL_YAW_DECEL, .lag = .035f,
    .nominal_v = 8.3f, .motor_gain = {127.913f,119.663f}, .motor_tau = {.10405f,.09616f},
    .ground_scale_at_half_fan = .976f, .ground_scale_slope = 0.f,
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
