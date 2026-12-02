#ifndef MYGO_OUTER_LAP_PARAMS_H
#define MYGO_OUTER_LAP_PARAMS_H

/* The speed profile comes from numbered_speed.inc. This switch sets the sampling cadence. */
#ifndef MYGO_HIGH_SPEED_MODE
#define MYGO_HIGH_SPEED_MODE 0
#endif

#if MYGO_HIGH_SPEED_MODE
enum { MYGO_VISION_INTERVAL_MS = 12, WHEEL_PERIOD_MS = 2 };
#else
enum { MYGO_VISION_INTERVAL_MS = 55, WHEEL_PERIOD_MS = 5 };
#endif

/* Both encoders count forward positively. Shared odometry uses right-wheel counts. */
enum {
    LEFT_COUNTS_PER_REV = 4002,
    RIGHT_COUNTS_PER_REV = 4209,
    ODOMETRY_CPR_DELTA = RIGHT_COUNTS_PER_REV - LEFT_COUNTS_PER_REV
};

#endif
