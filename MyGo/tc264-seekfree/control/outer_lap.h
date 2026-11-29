#ifndef MYGO_OUTER_LAP_H
#define MYGO_OUTER_LAP_H

#include "vision.h"

/* Positive wheel counts mean vehicle-forward on both sides. */
enum Phase { WAIT, STRAIGHT, APPROACH, PIVOT, FINAL_LINE, PARKED, FAULT };
/* Positive wheel targets in thousandths of a wheel revolution per second. */
enum { STRAIGHT_SPEED=8000, APPROACH_SPEED=3000, GAP_SPEED=2100, MAX_WHEEL_SPEED=9600 };
enum Fault { KEY_STOP=1, VOLTAGE, NO_CAMERA, NO_LINE, NO_PROGRESS, DISTANCE, TIME_LIMIT, WRONG_WAY,
             PAD_FAULT, MOTOR_CLOCK, DRIVE_EXPIRED, IMU_LOST, TURN_LIMIT, FAN_SIGNAL };
typedef struct RouteControl {
    int phase, fault, age_ms, motion_ms, left0, right0, approach_count;
    int confirmations, misses, no_motion, last_left, last_right, fresh;
    int press_state, press_ms, released_ms, seen_branch, guide_horizon_ms;
    int left_command, right_command;
    int yaw_goal, heading_mdeg, pivot_start_mdeg;
    int corners, origin, first_leg, bottom_entry, return_leg, finish_at;
    int partial_ms;
    int preview_row, preview_ms, preview_odo;
    int arc_margin; /* latched at turn entry, mrps above the low-voltage base */
    int exit_near, exit_far; /* previous independently captured outgoing stripe */
    int paired_edges; /* 1 stripe, 2 object envelope + far stem, 3 consistent VSYNC pair */
    int guide_heading, guide_distance;
    short unseen_ms, trim_cdps;
} RouteControl;

enum { BRIDGE_MS=390, CAUTIOUS_MS=360, ARC_MS=280, BRIDGE_COUNTS=9200 };

/* Only a fresh VSYNC pair can advance this history. The full stripe provides
   the entry direction and a fixed travel bound across the printed gap. */
typedef struct {
    unsigned tick;
    int odo, far_x, heading, samples;
    unsigned renewals;
} UpperHistory;

int guide_limit(const RouteControl *s, int age, int odo);
void remember_heading(RouteControl *s, RouteView v, int odo);
int accept_upper_pair(UpperHistory *h, const RouteControl *s, RouteView v, int proof,
                      int entry_odo, int entry_near, int entry_far, int anchor_ms,
                      int odo, int last_view_ms, unsigned tick, unsigned ticks_per_ms, int heading);
int outer_corner(RouteView v);
int lap_odo(int left, int right);
void enter_phase(RouteControl *s, int phase, int left, int right);
void trip(RouteControl *s, int why);
void rolling_left(RouteControl *s, int yaw_cdps, int dt);
void begin_left(RouteControl *s, int left, int right, int cv);
void route_decide_timed(RouteControl *s, RouteView v, int captured, int pressed, int cv,
                        int dt, int left, int right, int torque_applied, int view_age_ms);
void route_decide(RouteControl *s, RouteView v, int captured, int pressed, int cv,
                  int dt, int left, int right, int torque_applied);

#endif
