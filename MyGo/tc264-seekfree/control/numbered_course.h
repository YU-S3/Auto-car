#ifndef MYGO_NUMBERED_COURSE_H
#define MYGO_NUMBERED_COURSE_H

#include "outer_lap.h"

#if defined(MYGO_NUMBERED_COURSE) && MYGO_NUMBERED_COURSE != 1
#error Use MYGO_ROUTE_PLAN_MODE to select a route. Fixed outer-lap builds are archived in field-tests.
#endif
typedef struct {
    float x, y, travel, last_seen_travel;
    int edge, initialized, finish_ms, next_bend, bend_end_mm, relocalized_bend, last_reloc_mm;
    float vx, vy, previous_heading, yaw_goal, yaw_slope, mean_rps, target_rps, accel_rps2, speed_integral;
    float eso_rate, eso_dist;

    unsigned last_seen_ms, start_ms, used_frame, reloc_count;
} CourseFollower;

void course_control(CourseFollower *f, RouteControl *r, RouteView view,
                    const int delta[2], const int wheel_mrps[2], int yaw_cdps,
                    unsigned now, int dt, int fresh_line, unsigned frame, int powered, int goal[2]);
void course_allocate(const CourseFollower *f, int pivot, int yaw_cdps, int cv, int duty[2]);
int course_drs_eligible(const CourseFollower *f, const RouteControl *r);
#endif
