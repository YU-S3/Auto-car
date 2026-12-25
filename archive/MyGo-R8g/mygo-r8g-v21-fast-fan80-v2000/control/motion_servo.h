/* 2 ms body yaw servo, differential kinematics and two independent wheel servos. */
#ifndef MYGO_MOTION_SERVO_H
#define MYGO_MOTION_SERVO_H
#include "vehicle_model.h"
#include <stdbool.h>

typedef struct {
    float forward, turn_weight, yaw_i, wheel_i[2], last_rps[2];
    float yaw_lpf, wheel_accel_mps2, brake_rate;
    int forward_only, last_turning, stopping;
} MotionServo;

static inline void motion_targets(MotionServo *s, float speed, float demand, float yaw,
                                 int turning, float ground_scale, float max_rps, float dt, int goal[2])
{
    float previous = s->forward;
    int stop_requested = !turning && speed <= car_model.stop_demand;
    float limit = speed >= previous ? car_model.accel : car_model.brake;
    if (stop_requested) limit = fmaxf(car_model.brake,car_model.stop_brake);
    if (speed < previous - .01f) {
        s->brake_rate = fminf(limit, s->brake_rate + limit * dt / .050f);
        limit = s->brake_rate;
    } else {
        s->brake_rate = 0.f;
    }
    float step = dt * vm_longitudinal(previous,yaw,limit);
    s->forward += vm_bound(speed-previous,-step,step);
    s->wheel_accel_mps2 = dt > 0.f ? vm_bound((s->forward-previous)/(dt*ground_scale),
        -car_model.wheel_accel_limit,car_model.wheel_accel_limit) : 0.f;
    s->forward_only = !stop_requested && !turning && speed >= s->forward - .1f;
    float yaw_tau = .008f - .004f * s->turn_weight;
    s->yaw_lpf += (yaw-s->yaw_lpf)*dt/(yaw_tau+dt);
    s->turn_weight += (turning-s->turn_weight)*dt/(.018f+dt);
    float error = demand-s->yaw_lpf;
    if (s->last_turning && !turning) s->yaw_i *= .25f;
    bool unwind = turning && fabsf(s->yaw_lpf) > fabsf(demand)+.5f && s->yaw_lpf*demand >= 0.f;
    if (unwind && error*s->yaw_i < 0.f) s->yaw_i *= .85f;
    if (!turning && error*s->yaw_i < 0.f) s->yaw_i *= .88f;
    float ctrl_error = turning ? vm_bound(error, -3.5f, 3.5f) : error;
    float integral = vm_bound(s->yaw_i+3.5f*ctrl_error*dt,-2.f,2.f);
    float authority = unwind ? 1.25f : .70f + .30f * s->turn_weight;
    float corrected = demand+authority*ctrl_error+integral;
    float eff_speed = fmaxf(speed,s->forward);
    if (!turning && eff_speed > car_model.stop_demand && eff_speed < car_model.low_yaw_full) {
        float t = vm_bound((eff_speed-car_model.low_yaw_start)/
                           (car_model.low_yaw_full-car_model.low_yaw_start),0.f,1.f);
        corrected = demand*t + (authority*error+integral)*t*t;
    }
    float side_limit = max_rps * fminf(vm_roll(0),vm_roll(1));
    float forward = s->forward / ground_scale;
    float requested_delta = car_model.half_track * corrected;
    int rolling = s->forward_only && s->forward > car_model.stop_demand;
    float floor_speed = fminf(car_model.rolling_floor,side_limit);
    float delta_limit = side_limit;
    if (rolling) {
        /* Preserve the cruise mean. Allow at most 0.15 m/s differential per
         * side at crawl speed, where the positive floor can require a shift. */
        delta_limit = fminf(.5f*fmaxf(0.f,side_limit-floor_speed),
                            fmaxf(forward-floor_speed,.15f));
    }
    float delta = vm_bound(requested_delta,-delta_limit,delta_limit);
    if ((requested_delta-delta)*ctrl_error <= 0.f)
        s->yaw_i = integral;
    float mean = fminf(forward,side_limit-fabsf(delta));
    if (rolling) mean = fmaxf(mean,floor_speed+fabsf(delta));
    goal[0] = (int)lroundf(1000.f*(mean-delta)/vm_roll(0));
    goal[1] = (int)lroundf(1000.f*(mean+delta)/vm_roll(1));
    s->last_turning = turning;
    s->stopping = stop_requested;
}

/* Forward drive clips each wheel independently. Turns and active braking
 * retain signed differential priority within the same supply budget. */
static inline void motion_drive(MotionServo *s, const int goal[2], const int measured[2],
                                float volts, float budget, float dt, int duty[2])
{
    float raw[2], trial[2], error[2];
    const float cap = .001f*MYGO_PWM_LIMIT;
    float half_budget = vm_bound(.5f*budget,0.f,cap);
    for (int i=0; i<2; ++i) {
        float target = .001f*goal[i];
        error[i] = target - .001f*measured[i];
        s->last_rps[i] = target; /* diagnostic snapshot */
        float ff = (target + car_model.motor_tau[i]*s->wheel_accel_mps2/vm_roll(i)) / car_model.motor_gain[i]
                   * car_model.nominal_v / fmaxf(7.2f,volts);
        trial[i] = vm_bound(s->wheel_i[i] + .30f*error[i]*dt,-.35f,.35f);
        raw[i] = ff + .010f*error[i] + trial[i];
    }
    float applied[2];
    if (s->forward_only) {
        float floor_pwm = fminf(.005f,half_budget);
        for (int i=0; i<2; ++i)
            applied[i] = goal[i]>0 ? vm_bound(raw[i],floor_pwm,cap) : 0.f;
        float sum = applied[0]+applied[1];
        if (sum > budget && sum > 0.f) {
            float available = fmaxf(budget,0.f);
            float k = available/sum;
            /* Proportional scaling can put the smaller wheel below its floor.
             * Reserve its share from the same budget, including for odd budgets. */
            float left_floor = goal[0]>0 ? floor_pwm : 0.f;
            float right_floor = goal[1]>0 ? floor_pwm : 0.f;
            applied[0] = vm_bound(applied[0]*k,left_floor,available-right_floor);
            applied[1] = available-applied[0];
        }
    } else {
        float diff = vm_bound(.5f*(raw[1]-raw[0]),-half_budget,half_budget);
        float room = fminf(half_budget,cap-fabsf(diff));
        float common = vm_bound(.5f*(raw[0]+raw[1]),-room,room);
        applied[0] = common-diff;
        applied[1] = common+diff;
    }
    for (int i=0; i<2; ++i) {
        bool at_rest = s->stopping && goal[i] == 0 && measured[i] <= 500;
        if (at_rest) applied[i] = fmaxf(0.f, applied[i]);
        if ((!at_rest || trial[i] >= s->wheel_i[i]) &&
            (raw[i]-applied[i])*error[i] <= .00001f) s->wheel_i[i] = trial[i];
        duty[i] = (int)lroundf(1000.f*applied[i]);
    }
    /* Independent rounding can spend the last count twice on an odd budget. */
    if (s->forward_only && duty[0]+duty[1] > (int)lroundf(2000.f*half_budget))
        --duty[duty[1] > duty[0] ? 1 : 0];
}
#endif
