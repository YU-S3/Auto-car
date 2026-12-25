#ifndef MOTION_API_H
#define MOTION_API_H

/* Keep enum values compatible with the existing stop diagnostics. */
typedef enum {
    STOP_REASON_NONE = 0,
    STOP_REASON_TIMEOUT,
    STOP_REASON_ROUTE_END,
    STOP_REASON_LINE_LOST,
    STOP_REASON_PITCH_LIMIT,
    STOP_REASON_LINE_AND_PITCH,
    STOP_REASON_STALL_LEFT,
    STOP_REASON_STALL_RIGHT,
    STOP_REASON_STALL_BOTH,
    STOP_REASON_YAW_PROTECTION
} StopReason;

/* Speeds are signed encoder counts per existing control tick, not m/s.
 * Deviation uses the existing image-error sign and scale; angles are degrees.
 * Commands are passed by value through a caller-owned stack object on CPU0.
 * This API does not introduce a cross-core shared command mailbox.
 */
typedef struct {
    int base_speed;
    int path_deviation;
    int planned_speed;
    int use_planned_speed;
    int reduce_downforce;
    float turn_damping_scale;
} MotionCommand;

typedef struct {
    int left_speed;
    int right_speed;
    int left_ticks;
    int right_ticks;
    float yaw;
} MotionFeedback;

void motion_execute(const MotionCommand *command);
MotionFeedback motion_get_feedback(void);
int motion_left_ticks(void);
int motion_right_ticks(void);
int motion_is_stopped(void);
void car_stop(StopReason reason);
float get_yaw(void);
float get_pitch(void);
float get_continuous_yaw(void);
float get_gyro_z_peak_abs(void);
void fork_mileage_report_begin(void);
void fork_exit_mileage_report_capture(int fork_index, int angle_difference);
float motion_turn_damping_scale(void);

#endif
