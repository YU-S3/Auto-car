#ifndef PLANNING_API_H
#define PLANNING_API_H
#include "motion_api.h"

MotionCommand planning_get_command(int base_speed, int speed_limit);
void planning_accept_feedback(const MotionFeedback *feedback);
void planning_record_tick(void);
void planning_process_frame(void);

#endif
