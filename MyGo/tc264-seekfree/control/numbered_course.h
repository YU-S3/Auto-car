#ifndef MYGO_NUMBERED_COURSE_H
#define MYGO_NUMBERED_COURSE_H

#include "outer_lap.h"

#ifndef MYGO_NUMBERED_COURSE
#define MYGO_NUMBERED_COURSE 0
#endif

#if MYGO_NUMBERED_COURSE
typedef struct {
    float x, y, travel, last_seen_travel;
    int edge, initialized, finish_ms, next_bend, bend_end_mm;
    float vx, vy, previous_heading, yaw_goal, yaw_slope, mean_rps, target_rps, accel_rps2, speed_integral;

    unsigned last_seen_ms, start_ms, used_frame;
} CourseFollower;

void course_control(CourseFollower *f, RouteControl *r, RouteView view,
                    const int delta[2], const int wheel_mrps[2], int yaw_cdps,
                    unsigned now, int dt, int fresh_line, unsigned frame, int powered, int goal[2]);
void course_allocate(const CourseFollower *f, int pivot, int yaw_cdps, int cv, int duty[2]);
#endif
#endif
