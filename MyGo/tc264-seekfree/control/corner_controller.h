/**
 * @file corner_controller.h
 * @brief Unified line-following and cornering state machine combining explore mode
 *        (unknown leg lengths) and continuous Euler-arc mode (learned/surveyed lengths).
 */
#ifndef MYGO_CORNER_CONTROLLER_H
#define MYGO_CORNER_CONTROLLER_H

#include <stdint.h>
#include "chassis_allocator.h"
#include "pose_history.h"
#include "segment_route.h"
#include "vision.h"

enum UnifiedPhase {
    UNIFIED_STRAIGHT = 0,
    UNIFIED_APPROACH,
    UNIFIED_ARC,
    UNIFIED_PIVOT,
    UNIFIED_EXIT,
    UNIFIED_TERMINAL,
    UNIFIED_PARKED,
    UNIFIED_FAULT
};

enum UnifiedFault {
    UNIFIED_FAULT_NONE = 0,
    UNIFIED_FAULT_NO_LINE = 4,
    UNIFIED_FAULT_BRAKING_WINDOW = 6,
    UNIFIED_FAULT_TIME_LIMIT = 8,
    UNIFIED_FAULT_TURN_LIMIT = 13,
    UNIFIED_FAULT_EXIT_LIMIT = 14,
    UNIFIED_FAULT_STOP_LIMIT = 15,
    UNIFIED_FAULT_ROUTE_INVALID = 16
};

typedef struct {
    JunctionView junction;
    uint32_t frame_seq;
    uint32_t observed_ms;
    uint32_t uncertainty_ms;
    int step_idx;
    int capture_odo;
    int capture_heading_mdeg;
    float capture_x_mm, capture_y_mm;
    int junction_range_mm;
    int junction_strong;
} UnifiedJunctionObs;

typedef struct {
    ExitStripe stripe;
    uint32_t frame_seq;
    uint32_t observed_ms;
    uint32_t uncertainty_ms;
    int bend_id;
    int capture_heading_mdeg;
    float capture_x_mm, capture_y_mm;
} UnifiedExitObs;

typedef struct {
    uint32_t now_ms;
    int dt_ms;
    int odo;
    int heading_mdeg;
    int yaw_cdps;
    int yaw_valid;
    int wheel_mrps[2];
    int cv;
    RouteView view;
    int fresh_line;
    uint32_t view_ms;
    uint32_t fresh_view_ms;
    uint32_t gap_ms;
    uint32_t uncertainty_ms;
    float cruise_mps;
    float max_wheel_rps;
    float accel_mps2;
    float brake_mps2;
    const PoseHistory *poses;
} UnifiedControlInput;

typedef struct {
    enum UnifiedPhase phase;
    enum UnifiedFault fault;
    int segment_idx;
    int ref_heading_mdeg;
    int turn_dir;
    int search_bend;
    int exit_near_hint;
    int exit_far_hint;
    int drs_eligible;
    int save_map_ready;
    ChassisTarget chassis;
} UnifiedControlOutput;

typedef struct {
    enum UnifiedPhase phase;
    enum UnifiedFault fault;
    int initialized;
    uint32_t start_ms;
    uint32_t phase_start_ms;
    uint32_t last_line_ms;
    int phase_start_odo;
    int seg_start_apex_odo;
    int origin_heading_mdeg;
    int ref_heading_mdeg;
    int entry_heading_mdeg;
    int exit_heading_mdeg;
    int pivot_start_heading_mdeg;
    int turn_dir;

    /* Corner candidate / relocalization state */
    int cand_frames;
    int cand_strong;
    int corner_odo;
    int corner_odo_valid;
    int corner_capture_odo;
    uint32_t corner_frame_seq;
    uint32_t corner_capture_ms;
    uint32_t corner_uncertainty_ms;
    float corner_x_mm, corner_y_mm;
    int relocalized_seg;

    /* Continuous arc / exit tracking state */
    float s_in_arc_mm;
    float turn_mix;
    float speed_mps;
    float prev_yaw_goal;
    float yaw_slope;

    /* Exit corridor confirmation */
    uint32_t exit_last_seq;
    uint32_t exit_good_ms;
    int exit_good_bend;
    int exit_frames;
    int exit_near_measured;
    int exit_released;
    float exit_innovation;
    float exit_good_innovation;
    float exit_near_error;
    float exit_visual_weight;

    /* Pending latest observations */
    int has_junction;
    uint32_t last_submitted_junc_seq;
    UnifiedJunctionObs pending_junction;
    int has_exit;
    uint32_t last_submitted_exit_seq;
    UnifiedExitObs pending_exit;

    StraightTD td;
} CornerController;

void corner_controller_init(CornerController *c, int start_odo,
                            int start_heading_mdeg, uint32_t now_ms);

void corner_controller_submit_junction(CornerController *c,
                                       const UnifiedJunctionObs *obs);

void corner_controller_submit_exit(CornerController *c,
                                   const UnifiedExitObs *obs);

UnifiedControlOutput corner_controller_tick(CornerController *c,
                                            SegmentRoute *route,
                                            const UnifiedControlInput *in);

#endif
