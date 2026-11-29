#ifndef MYGO_OUTER_LAP_PARAMS_H
#define MYGO_OUTER_LAP_PARAMS_H

/* Forward encoder counts per wheel revolution and the closed-loop cadence. */
enum {
    LEFT_COUNTS_PER_REV = 4002,
    RIGHT_COUNTS_PER_REV = 4209,
    WHEEL_PERIOD_MS = 5,
    ODOMETRY_CPR_DELTA = RIGHT_COUNTS_PER_REV - LEFT_COUNTS_PER_REV
};

/* Measured second-bend braking window in right-wheel revolutions. */
enum { SECOND_BEND_MIN_REV = 18, SECOND_BEND_MAX_REV = 26 };

/* Corner approach distance derived from the incoming elbow row. */
enum {
    APPROACH_REFERENCE_ROW = 66,
    APPROACH_COUNTS_AT_REFERENCE = 6391,
    APPROACH_COUNTS_PER_ROW = 140,
    APPROACH_MIN_COUNTS = 1400,
    APPROACH_MAX_COUNTS = 7100,
    APPROACH_BRAKE_COUNTS = 600,
    APPROACH_HALF_REV_COUNTS = 2053
};

#endif
