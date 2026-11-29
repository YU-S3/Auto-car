#ifndef MYGO_OUTER_LAP_H
#define MYGO_OUTER_LAP_H

#include "vision.h"

/* Positive wheel counts mean vehicle-forward on both sides. */
enum Phase { WAIT, STRAIGHT, APPROACH, PIVOT, FINAL_LINE, PARKED, FAULT };
/* Positive wheel targets in thousandths of a wheel revolution per second. */
enum { STRAIGHT_SPEED=8000, APPROACH_SPEED=3000, GAP_SPEED=2100, MAX_WHEEL_SPEED=9600 };
enum Fault { KEY_STOP=1, VOLTAGE, NO_CAMERA, NO_LINE, NO_PROGRESS, DISTANCE, TIME_LIMIT, WRONG_WAY,
             PAD_FAULT, MOTOR_CLOCK, DRIVE_EXPIRED, IMU_LOST, TURN_LIMIT, FAN_SIGNAL };
typedef struct {
    int phase, fault, age_ms, motion_ms, left0, right0, approach_count;
    int confirmations, misses, no_motion, last_left, last_right, fresh;
    int press_state, press_ms, released_ms, seen_branch, diode_at_start;
    int left_command, right_command;
    int yaw_goal, heading_mdeg, pivot_start_mdeg;
    int corners, origin, first_leg, bottom_entry, return_leg, finish_at;
    int partial_ms;
    int preview_row, preview_ms, preview_odo;
    int arc_margin; /* latched at turn entry, mrps above the low-voltage base */
    int exit_near,exit_far; /* previous independently captured outgoing stripe */
} RouteControl;

int outer_corner(RouteView v);
int lap_odo(int left, int right);
void enter_phase(RouteControl *s, int phase, int left, int right);
void trip(RouteControl *s, int why);
void rolling_left(RouteControl *s, int yaw_cdps, int dt);
void route_decide(RouteControl *s, RouteView v, int captured, int pressed, int cv,
                  int dt, int left, int right, int torque_applied);

#endif
