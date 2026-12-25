/* 2 ms body yaw servo, differential kinematics and two independent wheel servos. */
#ifndef MYGO_MOTION_SERVO_H
#define MYGO_MOTION_SERVO_H
#include "vehicle_model.h"

typedef struct {
    float forward, turn_weight, yaw_i, wheel_i[2], last_rps[2];
} MotionServo;

static inline void motion_targets(MotionServo *s, float speed, float demand, float yaw,
                                 int turning, float ground_scale, float max_rps, float dt, int goal[2])
{
    float limit = speed >= s->forward ? car_model.accel : car_model.brake;
    float step = dt * vm_longitudinal(s->forward,yaw,limit);
    s->forward += vm_bound(speed-s->forward,-step,step);
    float error = demand-yaw;
    /* Straight wheel torque has much less yaw authority than rolling in a turn.
     * Schedule wheel differential continuously as lateral scrub builds/releases. */
    s->turn_weight += (turning-s->turn_weight) * dt/(.018f+dt);
    float authority = 1.f + 9.f*(1.f-s->turn_weight);
    float integral = vm_bound(s->yaw_i + 5.f*error*dt,-3.f,3.f);
    float corrected = demand + .85f*authority*error + integral;
    float side_limit = max_rps * fminf(vm_roll(0),vm_roll(1));
    float delta = vm_bound(car_model.half_track * corrected,-side_limit,side_limit);
    if (fabsf(car_model.half_track*corrected) <= side_limit || corrected*error < 0.f)
        s->yaw_i = integral;
    float mean = fminf(s->forward/ground_scale,side_limit-fabsf(delta));
    goal[0] = (int)lroundf(1000.f*(mean-delta)/vm_roll(0));
    goal[1] = (int)lroundf(1000.f*(mean+delta)/vm_roll(1));
}

/* Allocate common mode after reserving the differential request. Under severe
 * voltage sag even differential authority is bounded by total absolute duty. */
static inline void motion_drive(MotionServo *s, const int goal[2], const int measured[2],
                                float volts, float budget, float dt, int duty[2])
{
    float raw[2], trial[2], error[2];
    const float cap = .001f*MYGO_PWM_LIMIT;
    for (int i=0; i<2; ++i) {
        float target = .001f*goal[i];
        error[i] = target - .001f*measured[i];
        float accel = vm_bound((target-s->last_rps[i])/dt,-95.f,95.f);
        s->last_rps[i] = target;
        float ff = (target + car_model.motor_tau[i]*accel) / car_model.motor_gain[i]
                   * car_model.nominal_v / fmaxf(7.2f,volts);
        trial[i] = vm_bound(s->wheel_i[i] + .12f*error[i]*dt,-.25f,.25f);
        raw[i] = ff + .011f*error[i] + trial[i];
    }
    float half_budget = vm_bound(.5f*budget,0.f,cap);
    float diff = vm_bound(.5f*(raw[1]-raw[0]),-half_budget,half_budget);
    float room = fminf(half_budget,cap-fabsf(diff));
    float common = vm_bound(.5f*(raw[0]+raw[1]),-room,room);
    for (int i=0; i<2; ++i) {
        float applied = common + (i ? diff : -diff);
        if ((raw[i]-applied)*error[i] <= .00001f) s->wheel_i[i] = trial[i];
        duty[i] = (int)lroundf(1000.f*applied);
    }
}
#endif
