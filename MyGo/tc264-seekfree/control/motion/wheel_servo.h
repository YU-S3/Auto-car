#ifndef MYGO_WHEEL_SERVO_H
#define MYGO_WHEEL_SERVO_H

#include <math.h>
#include "../common/vehicle_model.h"
#include "wheel_speed.h"

#define WHEEL_SERVO_KP_RPS 0.011f

typedef struct {
    float integral;
    float trial_integral;
    float last_rps;
    float goal_rps;
    float error_rps;
    float requested_pwm;
    int active;
} WheelServoChannel;

typedef struct {
    WheelServoChannel left;
    WheelServoChannel right;
    float pending_dt_s;
} WheelServoState;

typedef struct {
    float left_pwm;
    float right_pwm;
} WheelServoOutput;

static inline void wheel_servo_reset(WheelServoState *state)
{
    *state = (WheelServoState){0};
}

static inline float wheel_servo_clip(float value, float lo, float hi)
{
    return fmaxf(lo, fminf(value, hi));
}

static inline float wheel_servo_request(WheelServoChannel *wheel, int side,
                                        float goal_mps, float measured_mps,
                                        float supply, float dt_s)
{
    if (!isfinite(goal_mps) || !isfinite(measured_mps) || (goal_mps == 0.f && measured_mps == 0.f)) {
        *wheel = (WheelServoChannel){0};
        return 0.f;
    }

    const float roll = vm_roll(side);
    const float target = goal_mps / roll;
    const float meas = measured_mps / roll;
    const float accel = dt_s > 0.f ? vm_bound((target - wheel->last_rps) / dt_s, -95.f, 95.f) : 0.f;
    wheel->last_rps = target;
    wheel->active = 1;
    wheel->goal_rps = target;
    wheel->error_rps = target - meas;

    const float ff = (target + car_model.motor_tau[side] * accel) / car_model.motor_gain[side] * supply;
    wheel->trial_integral = vm_bound(wheel->integral + .12f * wheel->error_rps * dt_s, -.25f, .25f);
    wheel->requested_pwm = ff + WHEEL_SERVO_KP_RPS * wheel->error_rps + wheel->trial_integral;
    return wheel->requested_pwm;
}

/* Speeds are in m/s and battery voltage in cV. Supports signed bidirectional PWM
 * within [-cap, +cap] and total-absolute budget projection |uL| + |uR| <= budget. */
static inline WheelServoOutput wheel_servo_update(WheelServoState *state,
                                                  float goal_left_mps, float goal_right_mps,
                                                  float measured_left_mps, float measured_right_mps,
                                                  float pwm_max, float pwm_budget, float battery_cv,
                                                  float dt_s)
{
    if (!isfinite(pwm_max) || !isfinite(pwm_budget) || !isfinite(battery_cv) ||
        !(pwm_max > 0.f) || !(pwm_budget > 0.f) || !(battery_cv > 0.f)) {
        wheel_servo_reset(state);
        return (WheelServoOutput){0};
    }

    const float cap = fminf(pwm_max, .001f * MYGO_PWM_LIMIT);
    const float budget = fminf(pwm_budget, 2.f * cap);
    const float supply = car_model.nominal_v / fmaxf(7.2f, .01f * battery_cv);
    const float valid_dt = (dt_s > 0.f && dt_s <= .010f) ? dt_s : 0.f;
    state->pending_dt_s = valid_dt;

    const float raw_l = wheel_servo_request(&state->left, 0, goal_left_mps, measured_left_mps, supply, valid_dt);
    const float raw_r = wheel_servo_request(&state->right, 1, goal_right_mps, measured_right_mps, supply, valid_dt);
    if (!state->left.active && !state->right.active) {
        state->pending_dt_s = 0.f;
        return (WheelServoOutput){0};
    }

    /* 保留差速力矩请求后投影共模占空比，欠压时总绝对占空比同步收敛在预算内 */
    const float half_budget = vm_bound(.5f * budget, 0.f, cap);
    const float diff = vm_bound(.5f * (raw_r - raw_l), -half_budget, half_budget);
    const float room = fminf(half_budget, cap - fabsf(diff));
    const float common = vm_bound(.5f * (raw_l + raw_r), -room, room);
    return (WheelServoOutput){common - diff, common + diff};
}

/* Proportional braking authority vanishes at the desired forward speed. */
static inline float wheel_servo_forward_brake(float pwm, float excess_rps)
{
    return fmaxf(pwm, -WHEEL_SERVO_KP_RPS * fmaxf(0.f, excess_rps));
}

static inline void wheel_servo_accept_channel(WheelServoChannel *wheel, float applied)
{
    if (!wheel->active || !isfinite(applied)) return;
    if ((wheel->requested_pwm - applied) * wheel->error_rps <= .00001f) {
        wheel->integral = wheel->trial_integral;
    }
}

static inline void wheel_servo_accept(WheelServoState *state, float applied_left_pwm,
                                      float applied_right_pwm)
{
    const float dt_s = state->pending_dt_s;
    state->pending_dt_s = 0.f;
    if (!(dt_s > 0.f)) return;
    wheel_servo_accept_channel(&state->left, applied_left_pwm);
    wheel_servo_accept_channel(&state->right, applied_right_pwm);
}

#endif
