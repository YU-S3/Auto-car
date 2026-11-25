#include "zf_common_headfile.h"
#include "planning_api.h"

MotionCommand planning_get_command(int base_speed, int speed_limit)
{
    MotionCommand command = {0};
    int bounded_speed = constrain(base_speed, 0, speed_limit);
    command.base_speed = base_speed;
    command.path_deviation = return_error();
    command.use_planned_speed = speed_decision_enable;
    command.planned_speed = -1;
    if (!motion_is_stopped() && bounded_speed != 0 && command.use_planned_speed) {
        command.planned_speed = INS_Get_Target_Speed();
    }
    command.reduce_downforce = drs_enable && speed_decision_enable &&
        command.planned_speed == max_target_speed && INS_Is_DRS_Eligible();
    command.turn_damping_scale = state_get_turn_damping_scale();
    return command;
}

void planning_accept_feedback(const MotionFeedback *feedback)
{
    INS_Update(feedback->left_speed, feedback->right_speed, feedback->yaw);
}

void planning_record_tick(void)
{
    if (record_enable) { INS_Record_Trajectory(); }
}

void planning_process_frame(void)
{
    int threshold = otsuThreshold_fast();
    binarization(threshold);
    Dashedline_Makeup();
    search_line_main();
    state_update();
    caculate_error();
}
