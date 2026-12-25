#include "fast_route.h"
#if MYGO_FAST_ROUTE
#include "pose_history.h"
#include <stdlib.h>

#ifndef MYGO_EXIT_SETTLE_MM
#define MYGO_EXIT_SETTLE_MM 90
#endif
#ifndef MYGO_CRUISE_SIGHT_M
#define MYGO_CRUISE_SIGHT_M 0.515f
#endif

static void clear_anchor(FastRoute *r)
{
    r->anchored = r->candidate = false;
    r->anchor_odo_mm = -1;
    r->closest_row = 0;
    r->refine_cand = false;
    r->refine_mm = 0;
    r->refine_ms = 0;
}

static void clear_next_anchor(FastRoute *r)
{
    r->next_anchored = r->next_candidate = false;
    r->next_anchor_mm = -1;
    r->next_candidate_mm = r->next_closest_row = 0;
    r->next_candidate_ms = 0;
}

void fast_route_init(FastRoute *r, const RouteStep *steps, int count, int limit, int grid, uint32_t now)
{
    *r = (FastRoute){.steps=steps, .count=count, .step_limit=limit, .grid_heading=grid,
                     .arc_exit_step_idx=-1, .phase_ms=now, .arc_end_ms=now, .last_trigger_mm=MYGO_ARC_TRIGGER_MM};
    clear_anchor(r);
    clear_next_anchor(r);
}

static bool ports_match(const RouteStep *s, int ports)
{
    return (ports & s->expected_ports) == s->expected_ports && !(ports & s->forbidden_ports);
}

static bool is_turn(const RouteStep *s)
{
    return s->action == ROUTE_LEFT || s->action == ROUTE_RIGHT;
}

#ifndef MYGO_FAST_PLAN_MODE
#define MYGO_FAST_PLAN_MODE 0
#endif

static bool short_turn(const RouteStep *s)
{
    return is_turn(s) && s->dist_mm > 0 && s->dist_mm <= (MYGO_FAST_PLAN_MODE == 4 ? 800 : 600);
}

static bool step_is_short_turn(const FastRoute *r, int idx)
{
    if (idx < 0 || idx >= r->count || !is_turn(&r->steps[idx])) return false;
    return short_turn(&r->steps[idx]) || (idx + 1 < r->count && short_turn(&r->steps[idx + 1]));
}

static bool step_starts_u_turn(const FastRoute *r, int idx)
{
    if (idx < 0 || idx + 1 >= r->count || (r->step_limit && idx + 1 >= r->step_limit))
        return false;
    const RouteStep *next = &r->steps[idx + 1];
    return short_turn(next) && next->action == r->steps[idx].action;
}

/* Second center along the driven semicircle, in encoder coordinates. */
static int u_exit_anchor(const FastRoute *r)
{
    return r->prev_anchor_mm + (int)lroundf(.55f * r->u_dist_mm);
}

/* The encoder covers a shorter distance around a rounded grid corner. */
static int center_after_turn(int base, int distance, int trigger)
{
    return base + distance - (int)lroundf(.43f * trigger);
}

static int step_early_tol(int dist_mm)
{
    int tol = (int)lroundf(.20f * dist_mm);
    if (tol < 180) tol = 180;
    if (tol > 350) tol = 350;
    return tol;
}

static int step_window_tol(int dist_mm)
{
    int tol = (int)lroundf(.30f * dist_mm);
    if (tol < 320) tol = 320;
    if (tol > 550) tol = 550;
    return tol;
}

static int expected_center(const FastRoute *r, const RouteStep *s)
{
    if (r->step_base_was_turn)
        return center_after_turn(r->step_base_odo_mm, s->dist_mm, r->last_trigger_mm);
    return r->step_base_odo_mm + s->dist_mm;
}

/* Keep late-arc observations separate until the route advances. */
static void observe_next(FastRoute *r, const RouteStep *s, JunctionView j, uint32_t ms, int center)
{
    if (r->next_anchored) {
        if (j.cy > r->next_closest_row && abs(center - r->next_anchor_mm) <= 55) {
            r->next_anchor_mm = (r->next_anchor_mm + center + 1) / 2;
            r->next_closest_row = j.cy;
        }
        return;
    }
    bool pair = r->next_candidate && ms - r->next_candidate_ms <= 175u &&
                abs(center - r->next_candidate_mm) <= 55;
    bool close_single = s->action == ROUTE_STRAIGHT ? j.cy >= 36 : (j.cy >= 56 && j.confidence >= 85);
    if (pair || close_single) {
        r->next_anchor_mm = pair ? (center + r->next_candidate_mm + 1) / 2 : center;
        r->next_closest_row = j.cy;
        r->next_anchored = true;
        r->next_candidate = false;
        return;
    }
    r->next_candidate = true;
    r->next_candidate_ms = ms;
    r->next_candidate_mm = center;
}

bool fast_route_observe(FastRoute *r, int step, uint32_t seq, uint32_t ms,
                        int cap, int cap_heading_mdeg, JunctionView j)
{
    bool prelook = r->phase == FAST_ARC;
    int target = r->step_idx;
    if (!seq || (r->sequence && (int32_t)(seq - r->sequence) <= 0)) return false;
    if (prelook) {
        target += r->arc_is_u_turn ? 2 : 1;
        if (!r->arc_prelook || step != r->step_idx ||
            (r->step_limit && target >= r->step_limit)) return false;
    } else {
        int32_t since_arc = (int32_t)(ms - r->arc_end_ms);
        bool settle_ok = r->phase == FAST_EXIT_SETTLE && since_arc >= -25 &&
                         (step == target || (r->corners > 0 && step == r->arc_step_idx));
        bool straight_ok = r->phase == FAST_STRAIGHT && since_arc >= 0;
        if (!settle_ok && !straight_ok) return false;
    }
    if (target >= r->count) return false;
    r->sequence = seq;
    const RouteStep *s = &r->steps[target];
    bool prior_refine = r->refine_cand;
    r->refine_cand = false;
    if (s->action == ROUTE_STOP || !j.detected || j.cy < 24 || j.cy >= HEIGHT ||
        j.confidence < 75 || (j.cy < 28 && j.confidence < 80)) return false;
    int head_err_mdeg = pose_wrap_mdeg(cap_heading_mdeg - r->grid_heading);
    if (!prelook && abs(head_err_mdeg) > 22000) return false;
    if (r->phase == FAST_EXIT_SETTLE && is_turn(s) && !short_turn(s) && j.cy < 36)
        return false;
    if (prelook) {
        if (s->action == ROUTE_STRAIGHT) {
            if (j.cy < 32) return false;
        } else if (!is_turn(s) || s->dist_mm <= 0 || s->dist_mm > 650 ||
                   j.cy < 42 || j.confidence < 85) return false;
    }
    int center = cap + vision_ground_range_mm(j.cy);
    int base = prelook && r->arc_is_u_turn ? u_exit_anchor(r) : r->prev_anchor_mm;
    if (((prelook || r->corners) && center < base + 240) || center < r->suppress_until_mm)
        return false;
    if (s->dist_mm > 0) {
        int early_tol = step_early_tol(s->dist_mm);
        int late_tol = step_window_tol(s->dist_mm);
        int expected = expected_center(r, s);
        if (prelook)
            expected = r->arc_is_u_turn ? base + s->dist_mm
                                        : center_after_turn(base, s->dist_mm, r->last_trigger_mm);
        if (center < expected - early_tol || center > expected + late_tol) return false;
    }
    bool exact_ports = ports_match(s, j.ports);
    if (prelook) {
        if (exact_ports) observe_next(r, s, j, ms, center);
        return false;
    }
    if (!exact_ports) {
        if ((j.ports & s->forbidden_ports) && r->candidate &&
            abs(center - r->candidate_mm) <= 80)
            r->candidate = false;
        bool turn = s->action == ROUTE_LEFT || s->action == ROUTE_RIGHT;
        bool cross_arm = (j.ports & PORT_DOWN) && (j.ports & (PORT_LEFT | PORT_RIGHT));
        bool at_edge = !(j.ports & PORT_UP) &&
                       (((s->expected_ports & PORT_RIGHT) && j.cx >= 60) ||
                        ((s->expected_ports & PORT_LEFT) && j.cx <= 35));
        bool dead_end_ok = !(s->expected_ports & PORT_UP) && !(j.ports & PORT_UP) && j.cy >= 44;
        if (!turn || s->dist_mm <= 0 || j.confidence < 80 || abs(head_err_mdeg) > 15000 ||
            (j.ports & s->forbidden_ports) || !cross_arm || (!at_edge && !dead_end_ok)) return false;
    }
    if (r->anchored) {
        if (j.cy > r->closest_row && abs(center-r->anchor_odo_mm) <= 55) {
            r->anchor_odo_mm = (r->anchor_odo_mm + center + 1)/2;
            r->closest_row = j.cy;
        } else if (r->phase == FAST_STRAIGHT && exact_ports && r->closest_row < 48 &&
                   j.cy > r->closest_row && j.cy >= 30 && j.confidence >= 80) {
            if (prior_refine && ms - r->refine_ms <= 175u && abs(center - r->refine_mm) <= 55) {
                r->anchor_odo_mm = (center + r->refine_mm + 1) / 2;
                r->closest_row = j.cy;
            } else {
                r->refine_cand = true;
                r->refine_ms = ms;
                r->refine_mm = center;
            }
        }
        return false;
    }
    bool pair = r->candidate && ms-r->candidate_ms <= 175u && abs(center-r->candidate_mm) <= 55;
    bool settle_single = exact_ports && r->phase == FAST_EXIT_SETTLE &&
                         (s->action == ROUTE_STRAIGHT ? j.cy >= 32 : (short_turn(s) && j.cy >= 48));
    if (pair || settle_single) {
        r->anchor_odo_mm = pair ? (center+r->candidate_mm+1)/2 : center;
        r->closest_row = j.cy;
        r->anchored = true;
        r->bridge_chain = 0;
        return true;
    }
    r->candidate = true;
    r->candidate_ms = ms;
    r->candidate_mm = center;
    return false;
}

static void phase(FastRoute *r, enum FastPhase next, uint32_t now)
{
    if (next == FAST_STRAIGHT) {
        r->straight_psi_bias = 0.f;
        r->grid_adjust_mdeg = 0;
    }
    r->head_err_ms = 0;
    r->phase = next;
    r->phase_ms = now;
}

void fast_route_trigger_stop(FastRoute *r, const FastInput *in, int fault_code)
{
    if (r->phase >= FAST_STOP_BRAKE) return;
    r->fault_stopping = true;
    r->fault_code = fault_code;
    r->settled_ms = 0;
    phase(r, FAST_STOP_BRAKE, in->now);
}

static bool finished(const FastRoute *r)
{
    return r->step_idx >= r->count || (r->step_limit > 0 && r->step_idx >= r->step_limit);
}

/* 直道高质量白线切线角直校 grid_heading，快速消化单弯 IMU 残余误差。 */
void fast_route_align_grid(FastRoute *r, int travel_mm, int axis_mdeg)
{
    if (r->phase != FAST_STRAIGHT || finished(r) || r->anchored ||
        travel_mm - r->exit_mm < 150) return;
    const RouteStep *s = &r->steps[r->step_idx];
    if (is_turn(s) && s->dist_mm > 0 && expected_center(r, s) - travel_mm < 550) return;
    int err = pose_wrap_mdeg(axis_mdeg - r->grid_heading);
    if (abs(err) > 25000) return;
    int step = err / 4;
    if (step < -1500) step = -1500;
    if (step > 1500) step = 1500;
    int next_adj = r->grid_adjust_mdeg + step;
    if (next_adj < -22000) next_adj = -22000;
    if (next_adj > 22000) next_adj = 22000;
    int applied = next_adj - r->grid_adjust_mdeg;
    if (applied != 0) {
        r->grid_heading += applied;
        r->grid_adjust_mdeg = next_adj;
        float delta = pose_radians(applied);
        if (r->straight_psi_bias * delta > 0.f) {
            r->straight_psi_bias = delta > 0.f ? fmaxf(0.f, r->straight_psi_bias - delta)
                                               : fminf(0.f, r->straight_psi_bias - delta);
        }
    }
}

bool fast_lane_usable(RouteView view, int axis_error_mdeg)
{
    if (view.valid == 1)
        return view.support >= 14 && view.far_x >= 0 && view.far_x <= 95 &&
               abs(axis_error_mdeg) <= 30000;
    if (view.valid == COMPONENT_STEM)
        return view.support >= 16 && view.far_x >= 4 && view.far_x <= 91 &&
               abs(axis_error_mdeg) <= (view.support >= 30 ? 30000 : 20000);
    if (view.valid == 3 || view.valid == PAIRED_GAP)
        return view.far_x >= 8 && view.far_x <= 87 && abs(axis_error_mdeg) <= 20000;
    return view.valid == PAIRED_FAR && view.support >= 10 && view.far_x >= 16 &&
           view.far_x <= 79 && abs(axis_error_mdeg) <= 20000;
}

static int turn_trigger(const FastRoute *r, const FastInput *in, float arc_r)
{
    int dir = r->steps[r->step_idx].action == ROUTE_LEFT ? 1 : -1;
    int error = dir * pose_wrap_mdeg(in->heading_mdeg - r->grid_heading);
    if (error < -10000) error = -10000;
    if (error > 10000) error = 10000;
    return r->last_trigger_mm - (int)lroundf(1000.f * arc_r * sinf(pose_radians(error)));
}

static void enter_arc(FastRoute *r, const FastInput *in, bool visual)
{
    r->arc_step_idx = r->step_idx;
    r->arc_is_u_turn = step_starts_u_turn(r, r->step_idx);
    r->u_dist_mm = r->arc_is_u_turn ? r->steps[r->step_idx + 1].dist_mm : 0;
    r->arc_was_visual = visual;
    r->arc_prelook = false;
    clear_next_anchor(r);
    r->prev_anchor_mm = r->anchored ? r->anchor_odo_mm : in->travel_mm + MYGO_ARC_TRIGGER_MM;
    r->u_entry_rem_mm = r->prev_anchor_mm - in->travel_mm;
    r->u_prev_odo_mm = in->travel_mm;
    r->u_prev_heading_mdeg = in->heading_mdeg;
    r->u_arc_dx_mm = 0.f;
    r->arc_dy_mm = 0.f;
    r->bridge_chain = visual ? 0 : (r->bridge_chain + 1);
    r->arc_start_heading = in->heading_mdeg;
    r->direction = r->steps[r->step_idx].action == ROUTE_LEFT ? 1 : -1;
    r->prev_dir = r->direction;
    phase(r, FAST_ARC, in->now);
}

static void bridge_short_turn(FastRoute *r, const FastInput *in, float arc_r)
{
    const RouteStep *s = &r->steps[r->step_idx];
    bool chain_ok = r->step_base_visual || (r->bridge_chain < 2 && in->line_fresh);
    if (!chain_ok || r->step_idx != r->arc_exit_step_idx || !short_turn(s)) return;
    int center = expected_center(r, s);
    if (center - in->travel_mm <= turn_trigger(r, in, arc_r)) {
        r->anchor_odo_mm = center;
        r->anchored = true;
        enter_arc(r, in, false);
    }
}

/* The same residual-rate limit applies after the 90 mm settle phase expires. */
static bool short_reversal_ready(const FastRoute *r, const RouteStep *s, const FastInput *in)
{
    if (!short_turn(s)) return true;
    int next_dir = s->action == ROUTE_LEFT ? 1 : -1;
    if (r->prev_dir != -next_dir) return true;
    return in->travel_mm - r->exit_mm >= 25 && r->prev_dir * in->yaw_cdps <= 18000;
}

static void try_settle_turn(FastRoute *r, const FastInput *in, int travelled, int error, float arc_r)
{
    if (finished(r) || abs(error) > 12000) return;
    const RouteStep *s = &r->steps[r->step_idx];
    if (!is_turn(s) || !short_reversal_ready(r, s, in)) return;
    int min_settle_mm = short_turn(s) ? 0 : 30;
    if (travelled < min_settle_mm) return;
    if (!r->anchored) bridge_short_turn(r, in, arc_r);
    else if (r->anchor_odo_mm - in->travel_mm <= turn_trigger(r, in, arc_r))
        enter_arc(r, in, true);
}

static bool step_is_opposite_short(const FastRoute *r, int idx)
{
    if (idx < 0 || idx >= r->count || !is_turn(&r->steps[idx])) return false;
    const RouteStep *s = &r->steps[idx];
    return (short_turn(s) && idx > 0 && is_turn(s - 1) && s[-1].action != s->action) ||
           (idx + 1 < r->count && short_turn(s + 1) && s[1].action != s->action);
}

static void compute_step_kinematics(FastRoute *r, const FastInput *in, float *radius,
                                    float *cruise_speed, float *arc_speed)
{
    bool short_pair = !finished(r) && step_is_short_turn(r, r->step_idx);
    float arc_r = short_pair ? fminf(car_model.radius, .200f) : car_model.radius;
    bool u_turn = !finished(r) && (r->phase == FAST_ARC ? r->arc_is_u_turn : step_starts_u_turn(r, r->step_idx));
    bool opposite = !u_turn && step_is_opposite_short(r, r->step_idx);
    if (opposite) arc_r = fminf(car_model.radius, .165f);
    if (u_turn) {
        int span = r->phase == FAST_ARC ? r->u_dist_mm : r->steps[r->step_idx + 1].dist_mm;
        arc_r = vm_bound(.001f * (.5f * span - 22.f), .160f, .250f);
    }
    float turn = sqrtf(vm_lateral_limit() * arc_r);
    float cruise = fminf(.001f*MYGO_FAST_SPEED_MM_S, vm_brake_envelope(MYGO_CRUISE_SIGHT_M, in->speed, turn, .013f));
    float arc = fminf(cruise, turn);
    if (short_pair) arc = fminf(arc, .001f * MYGO_SHORT_TURN_SPEED_MM_S);
#if MYGO_FAST_PLAN_MODE == 4 && MYGO_FAST_SPEED_MM_S < 1500
    if (r->steps == MYGO_FINAL_28CORNER_PLAN && !finished(r) && is_turn(&r->steps[r->step_idx]))
        arc = fminf(arc, .001f * MYGO_SHORT_TURN_SPEED_MM_S);
#elif MYGO_FAST_PLAN_MODE == 3 && MYGO_FAST_SPEED_MM_S < 1500
    /* Only the low-speed survey caps every turn. At speed use short_pair above. */
    if (r->steps == MYGO_SURVEY_6CORNER_PLAN && !finished(r) && is_turn(&r->steps[r->step_idx]))
        arc = fminf(arc, .001f * MYGO_SHORT_TURN_SPEED_MM_S);
#endif
    if (opposite) arc = fminf(arc, 2.40f);
    int r_delta_mm = (int)lroundf(1000.f * (car_model.radius - arc_r));
    r->last_trigger_mm = MYGO_ARC_TRIGGER_MM + 10 + (int)lroundf((arc - 2.f) * 35.f) - r_delta_mm;
    *radius = arc_r;
    if (!finished(r) && short_turn(&r->steps[r->step_idx]))
        cruise = fminf(cruise, arc);
    *cruise_speed = cruise;
    *arc_speed = arc;
}

FastTarget fast_route_tick(FastRoute *r, const FastInput *in)
{
    FastTarget out = {0};
    float arc_r, cruise, arc;
    compute_step_kinematics(r, in, &arc_r, &cruise, &arc);
    out.speed = cruise;
    out.yaw = pose_radians(in->line_fresh ? in->line_yaw : in->heading_yaw);
    if (r->phase == FAST_STRAIGHT) {
        float dt = in->dt_ms > 0 ? fminf(.001f * (float)in->dt_ms, .02f) : .002f;
        r->last_tick_ms = in->now;
        int head_err = pose_wrap_mdeg(r->grid_heading - in->heading_mdeg);
        if (abs(head_err) > 35000) {
            r->head_err_ms += in->dt_ms > 0 ? in->dt_ms : 2;
            if (r->head_err_ms >= 40) fast_route_trigger_stop(r, in, WRONG_WAY);
        } else {
            r->head_err_ms = 0;
        }
        out.yaw = pose_radians(3 * head_err);
        if (in->line_fresh) {
            float px_err = 45.5f - (.70f * in->line_near_x + .30f * in->line_far_x);
            float ey_m = .003f * px_err;
            float psi_p = atanf(5.5f * ey_m / fmaxf(in->speed, .8f));
            float psi_err = pose_radians(pose_wrap_mdeg(in->heading_mdeg - r->grid_heading));
            float psi_target = vm_bound(psi_p + r->straight_psi_bias, -.314f, .314f);
            if (fabsf(psi_target - psi_err) < .09f)
                r->straight_psi_bias = vm_bound(r->straight_psi_bias + 3.0f * ey_m * dt, -.14f, .14f);
            psi_target = vm_bound(psi_p + r->straight_psi_bias, -.314f, .314f);
            out.yaw = vm_bound(9.f * (psi_target - psi_err), -2.1f, 2.1f);
            if (in->travel_mm - r->exit_mm >= 180 && fabsf(ey_m) < .125f &&
                fabsf(psi_target - psi_err) < .09f) {
                int step_mdeg = (int)lroundf(1.5f * r->straight_psi_bias * dt * 57295.7795f);
                int next_adj = r->grid_adjust_mdeg + step_mdeg;
                if (next_adj < -22000) next_adj = -22000;
                if (next_adj > 22000) next_adj = 22000;
                int applied = next_adj - r->grid_adjust_mdeg;
                if (applied != 0) {
                    r->grid_heading += applied;
                    r->grid_adjust_mdeg = next_adj;
                    r->straight_psi_bias -= pose_radians(applied);
                }
            }
        }
        if (out.yaw * head_err < 0.f) {
            if (abs(head_err) > 22000) out.yaw = pose_radians(2 * head_err);
            else if (abs(head_err) > 18000) out.yaw = 0.f;
        }
        out.yaw = vm_bound(out.yaw, -2.1f, 2.1f);
        bool off_line = !in->line_fresh || fabsf(45.5f - (float)in->line_near_x) > 22.f;
        float off_cap = fmaxf(1.55f, .78f * cruise);
        if (off_line && out.speed > off_cap) out.speed = off_cap;
    }
    if (r->phase == FAST_STRAIGHT && !finished(r)) {
        const RouteStep *s = &r->steps[r->step_idx];
        if (s->action == ROUTE_STOP) {
            float stop_mm = 1000.f*(in->speed*in->speed/(2.f*FAST_STOP_DECEL_MPS2) + .025f*in->speed);
#if MYGO_FAST_PLAN_MODE == 4
            /* Long-lap pose drift can put S behind the car before the last leg. */
            bool at_start = false;
#else
            bool at_start = fabsf(in->finish_cross_mm) <= 350.f &&
                in->finish_ahead_mm <= stop_mm && in->finish_ahead_mm >= -150.f;
#endif
            bool at_end = s->dist_mm > 0 && expected_center(r, s) - in->travel_mm <= (int)lroundf(stop_mm);
            if (at_start || at_end) {
                ++r->step_idx;
                r->straight_psi_bias = 0.f;
                phase(r, FAST_STOP_BRAKE, in->now);
            }
#if MYGO_FAST_PLAN_MODE != 4
            else if (in->finish_ahead_mm < -150.f) fast_route_trigger_stop(r, in, DISTANCE);
#endif
        } else if (s->action == ROUTE_STRAIGHT) {
            int center = r->anchored ? r->anchor_odo_mm : expected_center(r, s);
#if MYGO_FAST_PLAN_MODE == 4
            /* Preview the next turn without changing this crossing's trigger or anchor. */
            int next_idx = r->step_idx + 1;
            if ((r->anchored || s->dist_mm > 0) && next_idx < r->count &&
                (!r->step_limit || next_idx < r->step_limit)) {
                const RouteStep *next_s = &r->steps[next_idx];
                if (is_turn(next_s) && next_s->dist_mm > 0) {
                    FastRoute preview = *r;
                    preview.step_idx = next_idx;
                    float next_r, next_cruise, next_arc;
                    compute_step_kinematics(&preview, in, &next_r, &next_cruise, &next_arc);
                    int next_trig = turn_trigger(&preview, in, next_r);
                    int rem_next = (center - in->travel_mm) + next_s->dist_mm - next_trig;
                    out.speed = fminf(out.speed, vm_brake_envelope(.001f * rem_next,
                                                                  in->speed, next_arc, .013f));
                }
            }
#endif
            int clearance = r->anchored ? 60 : 200;
            if ((r->anchored || s->dist_mm > 0) && in->travel_mm >= center + clearance) {
                ++r->step_idx;
                r->straight_psi_bias = 0.f;
                r->grid_adjust_mdeg = 0;
                r->step_base_odo_mm = center;
                r->step_base_was_turn = false;
                r->step_base_visual = false;
                r->suppress_until_mm = center + (r->anchored ? 240 : 180);
                clear_anchor(r);
            }
        } else if (r->anchored) {
            int rem = r->anchor_odo_mm - in->travel_mm;
            int trig_eff = turn_trigger(r, in, arc_r);
            out.speed = fminf(out.speed, vm_brake_envelope(.001f*(rem-trig_eff),
                                                       in->speed, arc, .013f));
            bool near_fallback = r->closest_row >= 84;
#if MYGO_FAST_PLAN_MODE == 4
            if (r->steps == MYGO_FINAL_28CORNER_PLAN) near_fallback = false;
#elif MYGO_FAST_PLAN_MODE == 3
            /* Survey tracks use the anchored distance and heading compensation. */
            if (r->steps == MYGO_SURVEY_6CORNER_PLAN) near_fallback = false;
#endif
            if ((rem <= trig_eff || near_fallback) && short_reversal_ready(r, s, in))
                enter_arc(r, in, true);
        } else {
            if (s->dist_mm > 0 && !short_turn(s) && arc < cruise - .02f) {
                int rem_est = expected_center(r, s) - in->travel_mm;
                int trig_eff = turn_trigger(r, in, arc_r);
                out.speed = fminf(out.speed,
                    vm_brake_envelope(.001f * (rem_est - trig_eff - 180), in->speed, arc, .013f));
            }
            if (is_turn(s) && !short_turn(s) && s->dist_mm >= 1000 &&
                (s->forbidden_ports & PORT_UP)) {
                int rem_est = expected_center(r, s) - in->travel_mm;
                int trig_eff = turn_trigger(r, in, arc_r);
                if (rem_est <= trig_eff + 70)
                    out.speed = fminf(out.speed, fminf(arc, 1.80f));
                if (rem_est <= trig_eff - 30 &&
                    abs(pose_wrap_mdeg(r->grid_heading - in->heading_mdeg)) <= 12000) {
                    r->anchor_odo_mm = expected_center(r, s);
                    r->anchored = true;
                    enter_arc(r, in, false);
                }
            }
            if (in->travel_mm - r->exit_mm >= 30 &&
                abs(pose_wrap_mdeg(r->grid_heading - in->heading_mdeg)) <= 15000 &&
                short_reversal_ready(r, s, in)) {
                bridge_short_turn(r, in, arc_r);
            }
            if (r->phase == FAST_STRAIGHT && !r->anchored && s->dist_mm > 0 &&
                in->travel_mm > expected_center(r, s) + step_window_tol(s->dist_mm) + 180) {
                fast_route_trigger_stop(r, in, DISTANCE);
            }
        }
    }
    if (r->phase == FAST_ARC) {
        {
            int dd = in->travel_mm - r->u_prev_odo_mm;
            int mid_h = r->u_prev_heading_mdeg + pose_wrap_mdeg(in->heading_mdeg - r->u_prev_heading_mdeg) / 2;
            float rel = pose_radians(pose_wrap_mdeg(mid_h - r->grid_heading));
            r->u_arc_dx_mm += (float)dd * cosf(rel);
            r->arc_dy_mm += (float)dd * sinf(rel);
            r->u_prev_odo_mm = in->travel_mm;
            r->u_prev_heading_mdeg = in->heading_mdeg;
        }
        int turned = r->direction*(in->heading_mdeg-r->grid_heading);
        int arc_delta = r->direction * (in->heading_mdeg - r->arc_start_heading);
        int turns = r->arc_is_u_turn ? 2 : 1;
        int target_mdeg = turns * 90000;
        if (arc_delta < -15000 || turned > target_mdeg + 25000 || in->now-r->phase_ms > 2000u) {
            out.fault = TURN_LIMIT;
            return out;
        }
        float rem = pose_radians(target_mdeg-turned);
        if (turned < target_mdeg - 8000) {
            r->arc_prelook = turned >= target_mdeg - 28000;
            float ramp = vm_bound((in->now-r->phase_ms)/30.f,0.f,1.f);
            out.speed = arc;
            out.yaw = r->direction*fminf(ramp*arc/arc_r,
                          fminf(sqrtf(2.f*car_model.yaw_decel*rem),12.f*rem));
            return out;
        }
        r->grid_heading += r->direction * target_mdeg;
        r->step_idx += turns;
        r->arc_exit_step_idx = r->step_idx;
        r->corners += turns;
        r->straight_psi_bias = 0.f;
        if (r->arc_is_u_turn) {
            int virt = in->travel_mm - (int)lroundf((float)r->u_entry_rem_mm - r->u_arc_dx_mm);
            int lo = r->prev_anchor_mm + 50;
            if (virt < lo) virt = lo;
            if (virt > in->travel_mm) virt = in->travel_mm;
            r->prev_anchor_mm = virt;
            r->step_base_odo_mm = virt;
        } else {
            int dy_mm = (int)lroundf(fabsf(r->arc_dy_mm));
            int lo_dy = (int)lroundf(.75f * r->last_trigger_mm);
            int hi_dy = (int)lroundf(1.35f * r->last_trigger_mm);
            if (dy_mm < lo_dy) dy_mm = lo_dy;
            if (dy_mm > hi_dy) dy_mm = hi_dy;
            r->step_base_odo_mm = in->travel_mm - dy_mm;
        }
        r->step_base_was_turn = false;
        r->step_base_visual = r->arc_was_visual;
        r->arc_is_u_turn = false;
        r->u_dist_mm = 0;
        clear_anchor(r);
        if (r->next_anchored) {
            r->anchored = true;
            r->anchor_odo_mm = r->next_anchor_mm;
            r->closest_row = r->next_closest_row;
        } else if (r->next_candidate) {
            r->candidate = true;
            r->candidate_mm = r->next_candidate_mm;
            r->candidate_ms = r->next_candidate_ms;
        }
        clear_next_anchor(r);
        r->arc_prelook = false;
        r->arc_end_ms = in->now;
        r->exit_mm = in->travel_mm;
        phase(r, FAST_EXIT_SETTLE, in->now);
        compute_step_kinematics(r, in, &arc_r, &cruise, &arc);
        out.speed = cruise;
    }
    if (r->phase == FAST_EXIT_SETTLE) {
        int travelled = in->travel_mm-r->exit_mm;
        int error = pose_wrap_mdeg(r->grid_heading-in->heading_mdeg);
        if (abs(error) > 25000) { out.fault = WRONG_WAY; return out; }
        out.yaw = vm_bound(14.f * pose_radians(error) - .04f * in->yaw_rate, -2.6f, 2.6f);
        try_settle_turn(r, in, travelled, error, arc_r);
        if (r->phase == FAST_ARC) {
            out.speed = arc;
            out.yaw = 0.f; /* first tick of the new arc ramp */
        } else if (travelled >= MYGO_EXIT_SETTLE_MM) {
            phase(r, finished(r) ? FAST_STOP_BRAKE : FAST_STRAIGHT, in->now);
        }
    }
    if (r->phase == FAST_STRAIGHT && finished(r)) phase(r, FAST_STOP_BRAKE, in->now);
    if (r->phase >= FAST_STOP_BRAKE) {
        out.speed = out.yaw = 0.f;
        if (r->phase == FAST_STOP_BRAKE) {
            float l = in->wheel_mps[0], h = in->wheel_mps[1];
            r->settled_ms = fmaxf(fabsf(l),fabsf(h)) <= .12f ? r->settled_ms+in->dt_ms : 0;
            if (r->settled_ms >= 30 || (l < -.05f && h < -.05f))
                phase(r, FAST_HOLD, in->now);
        } else if (r->phase == FAST_HOLD && in->now-r->phase_ms >= 400u)
            phase(r, FAST_PARKED, in->now);
    }
    return out;
}
#endif
