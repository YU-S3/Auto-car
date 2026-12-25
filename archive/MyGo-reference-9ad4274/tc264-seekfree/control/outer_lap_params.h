/* Track profile and scheduler cadence. The model handles acceleration and braking. */
#ifndef MYGO_OUTER_LAP_PARAMS_H
#define MYGO_OUTER_LAP_PARAMS_H
#include "vehicle_model.h"

enum {
    MYGO_DEFAULT_STRAIGHT_MRPS = MYGO_HIGH_SPEED_MODE ? 40000 : 8000,
    MYGO_DEFAULT_MAX_WHEEL_MRPS = MYGO_HIGH_SPEED_MODE ? 48000 : 9600,
    MYGO_VISION_INTERVAL_MS = MYGO_HIGH_SPEED_MODE ? 12 : 55,
    WHEEL_PERIOD_MS = MYGO_HIGH_SPEED_MODE ? 2 : 5
};
#endif
