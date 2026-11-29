#ifndef MYGO_NUMBERED_COURSE_H
#define MYGO_NUMBERED_COURSE_H

#include "outer_lap.h"

#ifndef MYGO_NUMBERED_COURSE
#define MYGO_NUMBERED_COURSE 0
#endif

#if MYGO_NUMBERED_COURSE
typedef struct {
    float x, y, travel, last_seen_travel;
    int edge, initialized, finish_ms, next_bend;
    float acceleration[2], pace, pace_limit, encoder_yaw;
    int understeer_ms;
    unsigned last_seen_ms, start_ms;
} CourseFollower;

void course_control(CourseFollower *f, RouteControl *r, RouteView view,
                    const int delta[2], const int wheel_mrps[2], int yaw_cdps,
                    unsigned now, int dt, int fresh_line, int goal[2]);
int course_wheel_trim(const CourseFollower *f,int side,int pivot,int goal,int cv);
#endif
#endif
