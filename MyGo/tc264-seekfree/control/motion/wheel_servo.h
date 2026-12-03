#ifndef MYGO_WHEEL_SERVO_H
#define MYGO_WHEEL_SERVO_H

#include <math.h>
#include "../common/vehicle_model.h"
#include "wheel_speed.h"

typedef struct {
    float integral;
    float goal_mps;
    float error_mps;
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

static inline float wheel_servo_request(WheelServoChannel *wheel, float goal_mps,
                                        float measured_mps, float metres_per_rev,
                                        float supply, float breakaway)
{
    if (!(goal_mps > 0.f) || !isfinite(goal_mps) || !isfinite(measured_mps)) {
        *wheel = (WheelServoChannel){0};
        return 0.f;
    }

    wheel->active = 1;
    wheel->goal_mps = goal_mps;
    wheel->error_mps = goal_mps - measured_mps;
    const float ff_gain = supply / (COURSE_MEAN_GAIN_STRAIGHT * metres_per_rev);
    float requested = ff_gain * (goal_mps + .35f * wheel->error_mps) + wheel->integral;
    if (goal_mps > .5f * metres_per_rev && wheel->error_mps > 0.f) {
        const float fade = wheel_servo_clip(1.f - measured_mps / (3.f * metres_per_rev), 0.f, 1.f);
        requested = fmaxf(requested, breakaway * fade);
    }
    wheel->requested_pwm = requested;
    return fmaxf(requested, 0.f);
}

/* Speeds are in m/s and battery voltage in cV. Both PWM limits and outputs
 * use normalized duty. pwm_max applies per wheel and pwm_budget is their sum.
 * Call accept once after applying the final (possibly rounded or limited) PWM. */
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

    const float wheel_cap = fminf(pwm_max, COURSE_MAX_WHEEL_DUTY);
    const float budget = fminf(pwm_budget, 2.f * wheel_cap);
    const float supply = COURSE_NOMINAL_VOLTAGE_CV / fmaxf(battery_cv, COURSE_MIN_VOLTAGE_COMP_CV);
    /* COURSE_MEAN_GAIN_STRAIGHT is the bilateral mean rps/duty; use nominal wheel travel. */
    const float rev_m = 0.5f * (vehicle_model_metres_per_rev(0) + vehicle_model_metres_per_rev(1));
    state->pending_dt_s = dt_s > 0.f && dt_s <= .010f ? dt_s : 0.f;
    const float left = wheel_servo_request(&state->left, goal_left_mps, measured_left_mps,
                                          rev_m, supply, .001f * LEFT_BREAKAWAY);
    const float right = wheel_servo_request(&state->right, goal_right_mps, measured_right_mps,
                                           rev_m, supply, .001f * RIGHT_BREAKAWAY);

    const float single_cap = fminf(wheel_cap, budget);
    if (!state->left.active || !state->right.active) {
        if (!state->left.active && !state->right.active) state->pending_dt_s = 0.f;
        return (WheelServoOutput){fminf(left, single_cap), fminf(right, single_cap)};
    }

    /* Keep the direction of the two PI requests while reducing common duty. */
    float diff = .5f * (right - left);
    const float diff_cap = .5f * single_cap;
    diff = wheel_servo_clip(diff, -diff_cap, diff_cap);
    const float offset = fabsf(diff);
    const float mean_cap = fminf(.5f * budget, wheel_cap - offset);
    const float mean = wheel_servo_clip(.5f * (left + right), offset, mean_cap);
    return (WheelServoOutput){mean - diff, mean + diff};
}

static inline void wheel_servo_accept_channel(WheelServoChannel *wheel, float applied, float dt_s)
{
    if (!wheel->active || !isfinite(applied)) return;
    const float tracking_error = applied - wheel->requested_pwm;
    /* Scale integral acquisition by speed-relative error; hold same-sign load
     * compensation on large errors and bleed opposing integral rapidly. */
    const float e_full = fmaxf(.15f, .25f * wheel->goal_mps);
    const float e_off = fmaxf(.45f, .60f * wheel->goal_mps);
    const float abs_err = fabsf(wheel->error_mps);
    const float scale = abs_err <= e_full ? 1.f
        : (abs_err < e_off ? (e_off - abs_err) / (e_off - e_full) : 0.f);
    float integral_rate;
    if (!(scale > 0.f)) {
        integral_rate = wheel->error_mps * wheel->integral > 0.f
            ? 0.f : -10.f * wheel->integral;
    } else {
        integral_rate = .15f * scale * wheel->error_mps;
        if (wheel->error_mps < 0.f && wheel->integral > 0.f) {
            integral_rate -= 6.f * wheel->integral;
        }
    }
    const float deadband = .001f;
    if (tracking_error < -deadband || tracking_error > deadband) {
        if (integral_rate * tracking_error < 0.f) integral_rate = 0.f;
        integral_rate += 6.f * tracking_error;
    }
    wheel->integral = wheel_servo_clip(wheel->integral + dt_s * integral_rate, -.12f, .12f);
}

static inline void wheel_servo_accept(WheelServoState *state, float applied_left_pwm,
                                      float applied_right_pwm)
{
    const float dt_s = state->pending_dt_s;
    state->pending_dt_s = 0.f;
    if (!(dt_s > 0.f)) return;
    wheel_servo_accept_channel(&state->left, applied_left_pwm, dt_s);
    wheel_servo_accept_channel(&state->right, applied_right_pwm, dt_s);
}

#endif
