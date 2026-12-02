#ifndef MYGO_WHEEL_SPEED_H
#define MYGO_WHEEL_SPEED_H

/* Encoder velocity is in millirevolutions per second. Times are in milliseconds. */
typedef struct {
    int speed;
    int sign;       /* Requested wheel direction. */
    int sign_ms;
    int stall_ms;
} WheelLoop;

enum { RUN_DUTY_LIMIT = 750 };

/* The subtraction supports wraparound of the unsigned millisecond clock. */
int sample_is_fresh(unsigned completed, unsigned checked, unsigned limit);
void wheel_observe(WheelLoop *w, int steps, int cpr, int dt);
void wheel_record_target(WheelLoop *w, int goal, int dt);

#endif
