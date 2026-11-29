#ifndef MYGO_WHEEL_SPEED_H
#define MYGO_WHEEL_SPEED_H

#include "outer_lap_params.h"
#include "vision.h"

/* Duty is in permille, speed in millirevolutions per second, dt in ms. */
typedef struct {
    int position, speed, integral, duty, sign, sign_ms, stall_ms, deficit_ms;
} WheelLoop;
enum { RUN_DUTY_LIMIT=750, DEFICIT_LOG_MS=100,
       LEFT_BREAKAWAY=110, RIGHT_BREAKAWAY=135, OUTER_BREAKAWAY=150 };

int sample_is_fresh(unsigned completed, unsigned checked, unsigned limit);
int wheel_balance(const WheelLoop wheel[2], const int goal[2]);
int speed_update(WheelLoop *w, int goal, int steps, int cpr, int dt, int trim,
                 int breakaway, int *requested);
void shape_wheel_targets(int goal[2], const int last[2], int dt, int follow,
                         RouteView v, int yaw, int *settle_ms);

#endif
