#ifndef MYGO_VEHICLE_MODEL_H
#define MYGO_VEHICLE_MODEL_H

#include <math.h>
#include <stdint.h>
#include "course_dynamics.h"
#include "outer_lap_params.h"

/* Historical 1.70 m push calibration. The route ABI uses right-equivalent counts. */
static inline float vehicle_model_metres_per_count(int wheel)
{
    return wheel == 0 ? COURSE_LEFT_M_PER_COUNT : COURSE_RIGHT_M_PER_COUNT;
}

static inline float vehicle_model_metres_per_rev(int wheel)
{
    return vehicle_model_metres_per_count(wheel) * (wheel == 0 ? LEFT_COUNTS_PER_REV : RIGHT_COUNTS_PER_REV);
}

static inline float vehicle_model_centre_m(int left, int right)
{
    return 0.5f * (left * vehicle_model_metres_per_count(0) + right * vehicle_model_metres_per_count(1));
}

static inline int vehicle_model_route_odo(int left, int right)
{
    return (int)lroundf(vehicle_model_centre_m(left, right) / vehicle_model_metres_per_count(1));
}

static inline int vehicle_model_odo_delta_mm(int odo, int origin)
{
    return (int)lroundf((float)((int64_t)odo - origin) * (1000.f * vehicle_model_metres_per_count(1)));
}

static inline int vehicle_model_odo_mm(int odo)
{
    return vehicle_model_odo_delta_mm(odo, 0);
}

/* Physical millimetres to the legacy right-equivalent route counter. */
static inline int mygo_mm_to_counts(int mm)
{
    return (int)lroundf((float)mm / (1000.f * vehicle_model_metres_per_count(1)));
}

static inline float vehicle_model_wheel_mps(int wheel, int mrps)
{
    return 0.001f * mrps * vehicle_model_metres_per_rev(wheel);
}

static inline int vehicle_model_wheel_mrps(int wheel, float mps)
{
    return (int)lroundf(1000.f * mps / vehicle_model_metres_per_rev(wheel));
}

static inline float vehicle_model_nominal_mps(int mrps)
{
    return 0.5f * (vehicle_model_wheel_mps(0, mrps) + vehicle_model_wheel_mps(1, mrps));
}

#endif
