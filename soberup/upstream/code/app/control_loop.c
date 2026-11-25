#include "zf_common_headfile.h"
#include "control_loop.h"
#include "planning_api.h"
#include "app_hooks.h"

void app_control_tick(void)
{
    MotionCommand command;
    MotionFeedback feedback;
    /* Preserve record -> decide -> control -> update ordering on CPU0. */
    planning_record_tick();
    command = planning_get_command((int)basic_speed, encoder_max_val);
    motion_execute(&command);
    feedback = motion_get_feedback();
    planning_accept_feedback(&feedback);
}

int app_motion_enabled(void) { return set_f == 1; }

void app_on_motion_stop(void)
{
    if (record_enable) { menu_request_map_save_prompt(); }
}
