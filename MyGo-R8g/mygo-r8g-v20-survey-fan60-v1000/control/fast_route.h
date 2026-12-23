/* Camera-triggered grid route. All distances are ground mm from S3. */
#ifndef MYGO_FAST_ROUTE_H
#define MYGO_FAST_ROUTE_H
#ifndef MYGO_FAST_ROUTE
#define MYGO_FAST_ROUTE 0
#endif
#if MYGO_FAST_ROUTE
/* A1 terminal braking profile; cruise braking remains MYGO_MODEL_BRAKE. */
#define FAST_STOP_DECEL_MPS2 8.0f
#include "route_plan.h"
#include "outer_lap.h"
#include "motion_servo.h"
#include <stdbool.h>

#ifndef MYGO_FAST_SPEED_MM_S
#define MYGO_FAST_SPEED_MM_S 1500
#endif
#ifndef MYGO_SHORT_TURN_SPEED_MM_S
#define MYGO_SHORT_TURN_SPEED_MM_S MYGO_FAST_SPEED_MM_S
#endif
#ifndef MYGO_FAST_MAX_STEPS
#define MYGO_FAST_MAX_STEPS 0
#endif
#ifndef MYGO_ARC_TRIGGER_MM
#define MYGO_ARC_TRIGGER_MM 300
#endif
enum FastPhase { FAST_STRAIGHT, FAST_ARC, FAST_EXIT_SETTLE, FAST_STOP_BRAKE, FAST_HOLD, FAST_PARKED };
typedef struct {
    const RouteStep *steps;
    int count, step_idx, step_limit, grid_heading, direction, corners;
    enum FastPhase phase;
    int anchor_odo_mm, candidate_mm, closest_row, suppress_until_mm, exit_mm;
    int prev_anchor_mm, arc_start_heading, prev_dir;
    int step_base_odo_mm, last_trigger_mm;
    bool step_base_was_turn, step_base_visual;
    bool arc_prelook, arc_was_visual;
    bool arc_is_u_turn;
    int u_dist_mm, arc_step_idx, arc_exit_step_idx;
    int u_entry_rem_mm, u_prev_odo_mm, u_prev_heading_mdeg;
    float u_arc_dx_mm, arc_dy_mm;
    int bridge_chain;
    /* Late-arc candidates transfer to the next step at arc exit. */
    bool next_anchored, next_candidate;
    int next_anchor_mm, next_candidate_mm, next_closest_row;
    uint32_t next_candidate_ms;
    bool candidate, anchored, refine_cand;
    int refine_mm;
    uint32_t refine_ms;
    uint32_t sequence, phase_ms, candidate_ms, arc_end_ms;
    int head_err_ms;
    int settled_ms;
    bool fault_stopping;
    int fault_code;
    float straight_psi_bias;
    int grid_adjust_mdeg;
    uint32_t last_tick_ms;
} FastRoute;
typedef struct {
    uint32_t now;
    int dt_ms, travel_mm, heading_mdeg;
    float speed, yaw_rate, wheel_mps[2];
    int line_yaw, heading_yaw;
    int yaw_cdps, line_near_x, line_far_x;
    bool exit_stripe, line_fresh;
    float finish_ahead_mm, finish_cross_mm;
} FastInput;
typedef struct {
    float speed, yaw;
    enum Fault fault;
} FastTarget;
void fast_route_init(FastRoute *r, const RouteStep *steps, int count, int limit, int grid, uint32_t now);
bool fast_route_observe(FastRoute *r, int step, uint32_t sequence, uint32_t captured_ms,
                        int capture_mm, int capture_heading_mdeg, JunctionView j);
void fast_route_align_grid(FastRoute *r, int travel_mm, int axis_mdeg);
bool fast_lane_usable(RouteView view, int axis_error_mdeg);
void fast_route_trigger_stop(FastRoute *r, const FastInput *in, int fault_code);
FastTarget fast_route_tick(FastRoute *r, const FastInput *in);
void fast_stop_targets(MotionServo *servo, float yaw, float scale, float max_rps, float dt, int goal[2]);
#endif
#endif
