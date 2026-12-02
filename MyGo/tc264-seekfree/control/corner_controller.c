/**
 * @file corner_controller.c
 * @brief Unified straight-line TD control, explore/Euler-arc cornering,
 *        50 ms predictive exit settling, and far-to-near exit stripe handoff.
 */
#include "corner_controller.h"
#include "camera_geom.h"
#include "control_math.h"
#include <math.h>
#include <string.h>

enum {
    CTRL_TIME_LIMIT_MS = 120000,
    CTRL_VIEW_EXPIRE_MS = 450,
    CTRL_LINE_LOST_MS = 440,
    CTRL_OBS_MAX_AGE_MS = 175,
    CTRL_CORNER_MAX_RANGE_MM = 550,
    CTRL_CORNER_AGREE_MM = 45,
    CTRL_CORNER_PAIR_MS = 180,
    CTRL_CORNER_HIST_MS = 240,
    CTRL_APPROACH_LIMIT_MS = 1500,
    CTRL_APPROACH_LIMIT_MM = 620,
    CTRL_TURN_LEAD_MM = 115,
    CTRL_TURN_LATE_MM = 35,
    CTRL_TURN_LIMIT_MS = 1200,
    CTRL_TURN_LIMIT_MM = 360,
    CTRL_EXIT_LIMIT_MS = 700,
    CTRL_EXIT_LIMIT_MM = 340,
    CTRL_RELOC_MAX_MM = 60,
    CTRL_STOP_TOL_MM = 35,
    CTRL_STOP_OVERRUN_MM = 85
};

static float cc_clip(float v, float lo, float hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

static float cc_mix(float a, float b, float u)
{
    return a + u * (b - a);
}

static float cc_wrap_rad(float a)
{
    return remainderf(a, 6.2831853f);
}

static int cc_travel_mm(int odo, int origin)
{
    return (int)(((int64_t)odo - origin) * 72 / RIGHT_COUNTS_PER_REV);
}

static int cc_mm_to_counts(int mm)
{
    return mygo_mm_to_counts(mm);
}

static float cc_left_mm(int row, int x)
{
    return (STRAIGHT_CENTRE_X - x) * (float)TRACK_LINE_WIDTH_MM / (float)vision_expected_width(row);
}

static float cc_metres_per_pixel(int row)
{
    return 0.020f / (float)vision_expected_width(row);
}

static int cc_tangent_mdeg(int near_x, int far_x)
{
    return pose_mdeg(atan2f(cc_left_mm(58, far_x) - cc_left_mm(98, near_x),
                            (float)(vision_ground_range_mm(58) - vision_ground_range_mm(98))));
}

static float cc_brake_speed(float end_speed_mps, float room_mm, float brake_mps2)
{
    if (room_mm <= 0.f) return end_speed_mps;
    const float a = brake_mps2 > 0.5f ? brake_mps2 : 3.5f;
    return sqrtf(end_speed_mps * end_speed_mps + 2.f * a * (0.001f * room_mm));
}

static void cc_enter(CornerController *c, enum UnifiedPhase phase,
                     const UnifiedControlInput *in)
{
    c->phase = phase;
    c->phase_start_ms = in->now_ms;
    c->phase_start_odo = in->odo;
}

static void cc_fail(CornerController *c, enum UnifiedFault fault,
                    const UnifiedControlInput *in)
{
    c->fault = fault;
    cc_enter(c, UNIFIED_FAULT, in);
}

static void cc_reset_corner_state(CornerController *c)
{
    c->cand_frames = 0;
    c->cand_strong = 0;
    c->corner_odo = 0;
    c->corner_odo_valid = 0;
    c->corner_capture_odo = 0;
    c->corner_frame_seq = 0u;
    c->corner_capture_ms = 0u;
    c->corner_uncertainty_ms = 0u;
    c->has_junction = 0;
    c->has_exit = 0;
    c->exit_frames = 0;
    c->exit_good_bend = 0;
    c->exit_near_measured = 0;
    c->exit_released = 0;
    c->exit_visual_weight = 0.f;
    c->s_in_arc_mm = 0.f;
}

void corner_controller_init(CornerController *c, int start_odo,
                            int start_heading_mdeg, uint32_t now_ms)
{
    memset(c, 0, sizeof(*c));
    c->initialized = 1;
    c->phase = UNIFIED_STRAIGHT;
    c->start_ms = now_ms;
    c->phase_start_ms = now_ms;
    c->last_line_ms = now_ms;
    c->phase_start_odo = start_odo;
    c->seg_start_apex_odo = start_odo;
    c->origin_heading_mdeg = pose_wrap_mdeg(start_heading_mdeg);
    c->ref_heading_mdeg = c->origin_heading_mdeg;
    c->entry_heading_mdeg = c->origin_heading_mdeg;
    c->exit_heading_mdeg = c->origin_heading_mdeg;
    c->relocalized_seg = -1;
    c->turn_dir = 1;
    straight_td_reset(&c->td);
}

void corner_controller_submit_junction(CornerController *c,
                                       const UnifiedJunctionObs *obs)
{
    if (!c || !obs || !obs->frame_seq) return;
    if (c->last_submitted_junc_seq &&
        (int32_t)(obs->frame_seq - c->last_submitted_junc_seq) <= 0) {
        return;
    }
    c->last_submitted_junc_seq = obs->frame_seq;
    c->pending_junction = *obs;
    c->has_junction = 1;
}

void corner_controller_submit_exit(CornerController *c,
                                   const UnifiedExitObs *obs)
{
    if (!c || !obs || !obs->frame_seq) return;
    if (c->last_submitted_exit_seq &&
        (int32_t)(obs->frame_seq - c->last_submitted_exit_seq) <= 0) {
        return;
    }
    c->last_submitted_exit_seq = obs->frame_seq;
    c->pending_exit = *obs;
    c->has_exit = 1;
}

static int cc_junction_matches(const RouteSegment *seg, const UnifiedJunctionObs *obs)
{
    if (!seg || seg->action == ROUTE_STOP || !obs || !obs->junction.detected ||
        obs->junction_range_mm <= 0 || obs->junction_range_mm > CTRL_CORNER_MAX_RANGE_MM) {
        return 0;
    }
    int req = PORT_DOWN;
    if (seg->action == ROUTE_LEFT) req |= PORT_LEFT;
    if (seg->action == ROUTE_RIGHT) req |= PORT_RIGHT;
    if (seg->action == ROUTE_STRAIGHT) req |= PORT_UP;
    req |= seg->expected_ports;
    return (obs->junction.ports & req) == req;
}

static int cc_in_window(const RouteSegment *seg, int seg_travel_mm)
{
    if (!seg || seg->dist_source < SEG_DIST_PHOTO_EST || seg->window_mm <= 0 || seg->length_mm <= 0) {
        return 1;
    }
    const int lo = seg->length_mm - seg->window_mm;
    const int hi = seg->length_mm + seg->window_mm;
    return seg_travel_mm >= (lo > 0 ? lo : 0) && seg_travel_mm <= hi;
}

static void cc_process_junction(CornerController *c, SegmentRoute *route,
                                const RouteSegment *seg, const UnifiedControlInput *in)
{
    if (!c->has_junction) return;
    c->has_junction = 0;
    const UnifiedJunctionObs *obs = &c->pending_junction;
    if (obs->step_idx != route->active_idx) return;
    if ((in->now_ms - obs->observed_ms) > CTRL_OBS_MAX_AGE_MS) return;
    if (!cc_junction_matches(seg, obs)) return;
    if (abs(pose_wrap_mdeg(obs->capture_heading_mdeg - c->ref_heading_mdeg)) > 25000) return;

    const int meas_apex_odo = obs->capture_odo + cc_mm_to_counts(obs->junction_range_mm);
    const int seg_travel_mm = cc_travel_mm(meas_apex_odo, c->seg_start_apex_odo);
    if (!cc_in_window(seg, seg_travel_mm)) return;

    /* Known-distance mode: bounded longitudinal relocalization once per bend. */
    if (seg->dist_source >= SEG_DIST_LEARNED && seg->length_mm > 0 &&
        c->relocalized_seg != route->active_idx && obs->junction_strong) {
        const int planned_apex_odo = c->seg_start_apex_odo + cc_mm_to_counts(seg->length_mm);
        const int err_mm = cc_travel_mm(planned_apex_odo, meas_apex_odo);
        if (abs(err_mm) <= seg->window_mm + 40) {
            const int corr_mm = bound(err_mm / 2, -CTRL_RELOC_MAX_MM, CTRL_RELOC_MAX_MM);
            c->seg_start_apex_odo -= cc_mm_to_counts(corr_mm);
            c->relocalized_seg = route->active_idx;
        }
    }

    if (c->phase == UNIFIED_STRAIGHT && seg->dist_source < SEG_DIST_LEARNED) {
        cc_enter(c, UNIFIED_APPROACH, in);
    } else if (c->cand_frames) {
        const int diff_mm = abs(cc_travel_mm(meas_apex_odo, c->corner_odo));
        if (diff_mm > CTRL_CORNER_AGREE_MM ||
            (obs->observed_ms - c->corner_capture_ms) > CTRL_CORNER_PAIR_MS) {
            if (c->cand_frames >= 2 && c->cand_strong) return;
            c->cand_frames = 0;
            c->cand_strong = 0;
        }
    }

    c->corner_frame_seq = obs->frame_seq;
    c->corner_odo = meas_apex_odo;
    c->corner_odo_valid = 1;
    c->corner_capture_odo = obs->capture_odo;
    c->corner_capture_ms = obs->observed_ms;
    c->corner_uncertainty_ms = obs->uncertainty_ms;
    {
        const float theta = pose_radians(obs->capture_heading_mdeg);
        const float left = cc_left_mm(obs->junction.cy, obs->junction.cx);
        c->corner_x_mm = obs->capture_x_mm + (float)obs->junction_range_mm * cosf(theta) - left * sinf(theta);
        c->corner_y_mm = obs->capture_y_mm + (float)obs->junction_range_mm * sinf(theta) + left * cosf(theta);
    }
    c->cand_strong |= !!obs->junction_strong;
    if (c->cand_frames < 2) c->cand_frames++;
}

static void cc_advance_segment(CornerController *c, SegmentRoute *route,
                               const UnifiedControlInput *in,
                               int next_apex_odo, int from_turn)
{
    route->active_idx++;
    c->seg_start_apex_odo = next_apex_odo;
    c->ref_heading_mdeg = c->exit_heading_mdeg;
    c->entry_heading_mdeg = c->exit_heading_mdeg;
    cc_reset_corner_state(c);
    if (route->active_idx >= route->count) {
        cc_fail(c, UNIFIED_FAULT_ROUTE_INVALID, in);
        return;
    }
    const RouteSegment *next = &route->segments[route->active_idx];
    if (next->action == ROUTE_STOP) {
        cc_enter(c, UNIFIED_TERMINAL, in);
        (void)from_turn;
    } else {
        cc_enter(c, UNIFIED_STRAIGHT, in);
    }
}

static float cc_straight_yaw_rad_s(CornerController *c, const UnifiedControlInput *in)
{
    const float heading_err = pose_radians(pose_wrap_mdeg(c->ref_heading_mdeg - in->heading_mdeg));
    const float dt_s = 0.001f * (float)(in->dt_ms > 0 ? in->dt_ms : 1);
    if (!in->fresh_line || !in->view.valid) {
        straight_td_reset(&c->td);
        return cc_clip(3.f * heading_err, -9.f, 9.f);
    }
    const float tangent = pose_radians(cc_tangent_mdeg(in->view.near_x, in->view.far_x));
    const float raw_cross_m = 0.001f * cc_left_mm(98, in->view.near_x);
    straight_td_update(&c->td, raw_cross_m, 15.f, 1.f, dt_s);
    const float smooth_cross_m = straight_td_deadband_error(&c->td, 0.003f);
    const float td_damp = -0.05f * c->td.v2;
    float omega = cc_clip(3.f * tangent + 19.f * smooth_cross_m + td_damp, -14.f, 14.f);
    if (fabsf(heading_err) > 0.26f && omega * heading_err <= 0.f) {
        omega = cc_clip(3.f * heading_err, -9.f, 9.f);
    }
    return omega;
}

static void cc_exit_hint(const CornerController *c, const RouteSegment *seg,
                         int bend_id, const UnifiedControlInput *in,
                         int *search_bend, int *near_hint, int *far_hint)
{
    *search_bend = 0;
    if (!c->corner_odo_valid || !seg || bend_id <= 0) return;
    const float err = pose_radians(pose_wrap_mdeg(c->exit_heading_mdeg - in->heading_mdeg));
    if (fabsf(err) > 0.42f) return;

    float across_mm = 0.f;
    if (in->poses) {
        const float fwd = pose_radians(c->exit_heading_mdeg);
        const float dx = in->poses->x_mm - c->corner_x_mm;
        const float dy = in->poses->y_mm - c->corner_y_mm;
        across_mm = dx * sinf(fwd) - dy * cosf(fwd);
    }
    if (fabsf(across_mm) > 180.f) return;
    const float slope = tanf(err);
    const float offset_mm = across_mm / cosf(err);
    *near_hint = STRAIGHT_CENTRE_X -
                 (int)lroundf((offset_mm + (float)vision_ground_range_mm(98) * slope) *
                              (float)vision_expected_width(98) / (float)TRACK_LINE_WIDTH_MM);
    *far_hint = STRAIGHT_CENTRE_X -
                (int)lroundf((offset_mm + (float)vision_ground_range_mm(58) * slope) *
                             (float)vision_expected_width(58) / (float)TRACK_LINE_WIDTH_MM);
    if (*far_hint >= -8 && *far_hint < WIDTH + 8) {
        *search_bend = bend_id;
    }
}

static float cc_exit_vision_steer(CornerController *c, const SegmentRoute *route,
                                  const UnifiedControlInput *in,
                                  float ground_speed_mps, float dt_s, int search_bend)
{
    const float rate = (float)in->yaw_cdps / 5729.58f;
    const int bend_id = route->active_idx + 1;
    if (c->has_exit) {
        c->has_exit = 0;
        const UnifiedExitObs *obs = &c->pending_exit;
        const uint32_t age = in->now_ms - obs->observed_ms;
        const float age_s = 0.001f * (float)age;
        const int fresh = search_bend && obs->bend_id == bend_id && obs->frame_seq &&
                          obs->stripe.far_support && age <= 120u &&
                          fabsf(rate) * age_s <= 0.21f && ground_speed_mps * age_s <= 0.10f;
        if (obs->frame_seq != c->exit_last_seq && obs->bend_id == bend_id && search_bend) {
            c->exit_last_seq = obs->frame_seq;
            if (fresh) {
                const float relative = atan2f(
                    (STRAIGHT_CENTRE_X - obs->stripe.far_x) * cc_metres_per_pixel(58) -
                    (STRAIGHT_CENTRE_X - obs->stripe.near_x) * cc_metres_per_pixel(98),
                    0.001f * (float)(vision_ground_range_mm(58) - vision_ground_range_mm(98)));
                const float observed = pose_radians(obs->capture_heading_mdeg) + relative;
                const float expected = pose_radians(c->exit_heading_mdeg);
                const float innovation = cc_wrap_rad(observed - expected);
                if (fabsf(innovation) <= 0.26f) {
                    const uint32_t gap = obs->observed_ms - c->exit_good_ms;
                    const int agrees = c->exit_good_bend == bend_id && gap > 0u && gap <= 180u &&
                                       fabsf(cc_wrap_rad(innovation - c->exit_good_innovation)) <= 0.13f;
                    c->exit_frames = agrees ? 2 : 1;
                    c->exit_good_bend = bend_id;
                    c->exit_good_ms = obs->observed_ms;
                    c->exit_good_innovation = innovation;
                    c->exit_innovation = innovation;
                    c->exit_near_error = cc_clip(0.001f * cc_left_mm(98, obs->stripe.near_x) * 4.5f, -0.25f, 0.25f);
                    c->exit_near_measured = obs->stripe.near_support > 0;
                } else {
                    c->exit_frames = 0;
                    c->exit_good_bend = 0;
                }
            } else {
                c->exit_frames = 0;
            }
        }
    }
    if (!search_bend || (in->now_ms - c->exit_good_ms) > 140u) {
        c->exit_frames = 0;
        c->exit_near_measured = 0;
    }
    const float w_target = c->exit_frames >= 2 ? 1.f : c->exit_frames ? 0.35f : 0.f;
    c->exit_visual_weight += cc_clip(w_target - c->exit_visual_weight, -dt_s / 0.03f, dt_s / 0.06f);
    const float lateral = (c->exit_near_measured && c->exit_frames >= 2) ? c->exit_near_error : 0.f;
    return c->exit_visual_weight * (cc_clip(4.f * c->exit_innovation, -0.6f, 0.6f) + lateral);
}

static float cc_settle_yaw(float remaining_rad, float yaw_rate_rad_s, int dir,
                           float omega, float progress)
{
    if (progress < 0.70f) return omega;
    const float forward_rate = fmaxf(0.f, (float)dir * yaw_rate_rad_s);
    const float predicted = (float)dir * remaining_rad - COURSE_EXIT_PREDICTION_S * forward_rate;
    const float weight = cc_clip((progress - 0.70f) / 0.30f, 0.f, 1.f);
    const float aligned = cc_clip(COURSE_EXIT_YAW_KP * predicted, -2.5f, 4.f);
    const float yaw_limit = fmaxf(0.f, 16.f * predicted);
    if (progress < 1.f) {
        const float blended = cc_mix((float)dir * omega, aligned, weight);
        return (float)dir * fminf(blended, cc_mix(18.f, yaw_limit, weight));
    }
    if (predicted < 0.f || forward_rate > COURSE_EXIT_YAW_RAD_S) {
        const float damped = fminf((float)dir * omega, predicted < 0.f ? aligned : yaw_limit);
        return (float)dir * damped;
    }
    return omega;
}

UnifiedControlOutput corner_controller_tick(CornerController *c,
                                            SegmentRoute *route,
                                            const UnifiedControlInput *in)
{
    UnifiedControlOutput out = {0};
    if (!c->initialized) {
        corner_controller_init(c, in->odo, in->heading_mdeg, in->now_ms);
    }
    const float dt_s = 0.001f * (float)(in->dt_ms > 0 ? (in->dt_ms > 200 ? 200 : in->dt_ms) : 1);
    const float wheel_circ_m = COURSE_WHEEL_DIAMETER_M * 3.14159265f;
    const float actual_mps = 0.0005f * (float)(in->wheel_mrps[0] + in->wheel_mrps[1]) * wheel_circ_m;
    const float yaw_rate = (float)in->yaw_cdps / 5729.58f;

    if (c->phase >= UNIFIED_PARKED) {
        out.phase = c->phase;
        out.fault = c->fault;
        out.segment_idx = route->active_idx;
        out.save_map_ready = route->map_dirty && c->phase == UNIFIED_PARKED;
        return out;
    }
    if (!route || route->active_idx < 0 || route->active_idx >= route->count) {
        cc_fail(c, UNIFIED_FAULT_ROUTE_INVALID, in);
        goto emit;
    }
    if ((in->now_ms - c->start_ms) > CTRL_TIME_LIMIT_MS) {
        cc_fail(c, UNIFIED_FAULT_TIME_LIMIT, in);
        goto emit;
    }
    if (in->fresh_line && in->view.valid) {
        c->last_line_ms = in->now_ms;
    }

    const RouteSegment *seg = &route->segments[route->active_idx];
    const int turn_sign = seg->action == ROUTE_LEFT ? 1 : (seg->action == ROUTE_RIGHT ? -1 : 0);

    if (c->phase == UNIFIED_STRAIGHT || c->phase == UNIFIED_APPROACH) {
        cc_process_junction(c, route, seg, in);
    }

    /* Observe-cadence limit prevents outrunning the camera sight band on straight/approach. */
    float speed_cap_mps = in->cruise_mps * 0.001f * (float)route->speed_scale_permille;
    if (speed_cap_mps < 0.30f) speed_cap_mps = 0.30f;
    if (in->cv > 0 && in->cv < 760) {
        const int derate = bound(in->cv - 700, 20, 60);
        speed_cap_mps = fmaxf(0.25f, speed_cap_mps * (float)derate / 60.f);
    }
    if (in->gap_ms > 0u) {
        const uint32_t elapsed = in->now_ms - in->fresh_view_ms;
        const uint32_t gap = in->gap_ms > elapsed ? in->gap_ms : elapsed;
        const float obs_mps = (float)PHOTO_CONFIRM_BAND_MM / (float)(2u * gap + in->uncertainty_ms + 1u);
        if (obs_mps < speed_cap_mps) speed_cap_mps = obs_mps;
    }
    if (!in->fresh_line && speed_cap_mps > 0.001f * (float)PHOTO_FALLBACK_MM_S) {
        speed_cap_mps = 0.001f * (float)PHOTO_FALLBACK_MM_S;
    }

    float target_mps = speed_cap_mps;
    float omega = 0.f;
    float mix_target = 0.f;

    /* ==================== Phase Logic ==================== */
    if (c->phase == UNIFIED_STRAIGHT) {
        if ((in->now_ms - c->last_line_ms) > CTRL_LINE_LOST_MS) {
            cc_fail(c, UNIFIED_FAULT_NO_LINE, in);
            goto emit;
        }
        omega = cc_straight_yaw_rad_s(c, in);
        if (seg->action == ROUTE_STOP) {
            cc_enter(c, UNIFIED_TERMINAL, in);
        } else if (seg->dist_source >= SEG_DIST_LEARNED && seg->length_mm > 0) {
            const int traveled_mm = cc_travel_mm(in->odo, c->seg_start_apex_odo);
            const int rad_mm = seg->turn_radius_mm > 0 ? seg->turn_radius_mm : SEGMENT_DEFAULT_RADIUS_MM;
            const int rem_to_arc = seg->length_mm - rad_mm - traveled_mm;
            const float v_end = 0.001f * (float)seg->corner_speed_mm_s;
            const float brk = cc_brake_speed(v_end, (float)rem_to_arc - actual_mps * 60.f, in->brake_mps2);
            if (brk < target_mps) target_mps = brk;

            /* Enter continuous approach / arc seamlessly at distance trigger. */
            if (rem_to_arc <= 0 && turn_sign != 0) {
                c->turn_dir = turn_sign;
                c->entry_heading_mdeg = c->ref_heading_mdeg;
                c->exit_heading_mdeg = pose_wrap_mdeg(c->origin_heading_mdeg + seg->exit_heading_mdeg);
                c->s_in_arc_mm = (float)(-rem_to_arc);
                if (!c->corner_odo_valid) {
                    const float fwd = pose_radians(c->entry_heading_mdeg);
                    const float rem_mm = (float)(seg->length_mm - traveled_mm);
                    c->corner_odo = c->seg_start_apex_odo + cc_mm_to_counts(seg->length_mm);
                    c->corner_x_mm = (in->poses ? in->poses->x_mm : 0.f) + rem_mm * cosf(fwd);
                    c->corner_y_mm = (in->poses ? in->poses->y_mm : 0.f) + rem_mm * sinf(fwd);
                    c->corner_odo_valid = 1;
                }
                cc_enter(c, UNIFIED_ARC, in);
            } else if (seg->action == ROUTE_STRAIGHT && traveled_mm >= seg->length_mm) {
                cc_advance_segment(c, route, in, c->seg_start_apex_odo + cc_mm_to_counts(seg->length_mm), 0);
            } else if (seg->window_mm > 0 && rem_to_arc <= seg->window_mm) {
                cc_enter(c, UNIFIED_APPROACH, in);
            }
        }
    }

    if (c->phase == UNIFIED_APPROACH) {
        if ((in->now_ms - c->last_line_ms) > CTRL_LINE_LOST_MS) {
            cc_fail(c, UNIFIED_FAULT_NO_LINE, in);
            goto emit;
        }
        omega = cc_straight_yaw_rad_s(c, in);
        if (seg->dist_source >= SEG_DIST_LEARNED && seg->length_mm > 0) {
            /* Learned mode approach: smoothly brake into Euler arc start. */
            const int traveled_mm = cc_travel_mm(in->odo, c->seg_start_apex_odo);
            const int rad_mm = seg->turn_radius_mm > 0 ? seg->turn_radius_mm : SEGMENT_DEFAULT_RADIUS_MM;
            const int rem_to_arc = seg->length_mm - rad_mm - traveled_mm;
            const float v_end = 0.001f * (float)seg->corner_speed_mm_s;
            const float brk = cc_brake_speed(v_end, (float)rem_to_arc - actual_mps * 60.f, in->brake_mps2);
            if (brk < target_mps) target_mps = brk;
            if (rem_to_arc <= 0 && turn_sign != 0) {
                c->turn_dir = turn_sign;
                c->entry_heading_mdeg = c->ref_heading_mdeg;
                c->exit_heading_mdeg = pose_wrap_mdeg(c->origin_heading_mdeg + seg->exit_heading_mdeg);
                c->s_in_arc_mm = (float)(-rem_to_arc);
                if (!c->corner_odo_valid) {
                    const float fwd = pose_radians(c->entry_heading_mdeg);
                    const float rem_mm = (float)(seg->length_mm - traveled_mm);
                    c->corner_odo = c->seg_start_apex_odo + cc_mm_to_counts(seg->length_mm);
                    c->corner_x_mm = (in->poses ? in->poses->x_mm : 0.f) + rem_mm * cosf(fwd);
                    c->corner_y_mm = (in->poses ? in->poses->y_mm : 0.f) + rem_mm * sinf(fwd);
                    c->corner_odo_valid = 1;
                }
                cc_enter(c, UNIFIED_ARC, in);
            } else if (seg->action == ROUTE_STRAIGHT && traveled_mm >= seg->length_mm) {
                cc_advance_segment(c, route, in, c->seg_start_apex_odo + cc_mm_to_counts(seg->length_mm), 0);
            }
        } else {
            /* Explore mode approach: visual candidate distance & 2-frame confirm. */
            const int range_mm = cc_travel_mm(c->corner_odo, in->odo);
            const int range_min = range_mm - PHOTO_RANGE_ERROR_MM;
            const int range_max = range_mm + PHOTO_RANGE_ERROR_MM;
            const int confirmed = c->cand_frames >= 2 && c->cand_strong;
            const int fresh = (in->now_ms - c->corner_capture_ms) <= CTRL_OBS_MAX_AGE_MS;
            const int local_mm = cc_travel_mm(in->odo, c->phase_start_odo);
            if (local_mm < -8 || local_mm > CTRL_APPROACH_LIMIT_MM ||
                (in->now_ms - c->phase_start_ms) >= CTRL_APPROACH_LIMIT_MS ||
                (in->now_ms - c->corner_capture_ms) > CTRL_CORNER_HIST_MS || range_max < 0) {
                if (confirmed && range_min <= CTRL_TURN_LEAD_MM) {
                    cc_fail(c, UNIFIED_FAULT_BRAKING_WINDOW, in);
                } else {
                    c->cand_frames = c->cand_strong = 0;
                    cc_enter(c, UNIFIED_STRAIGHT, in);
                }
                goto emit;
            }
            const float lag_mm = actual_mps * (60.f + (float)c->corner_uncertainty_ms);
            const float room_mm = (float)(range_min - CTRL_TURN_LEAD_MM) - lag_mm;
            const float v_turn = 0.650f;
            const float brk = cc_brake_speed(v_turn, room_mm, in->brake_mps2);
            if (brk < target_mps) target_mps = brk;
            if (!fresh && range_min <= CTRL_TURN_LEAD_MM) {
                target_mps = 0.f;
                omega = 0.f;
            }
            if (confirmed) {
                if (seg->action == ROUTE_STRAIGHT) {
                    if (fresh && range_mm <= CTRL_TURN_LATE_MM) {
                        const int measured = cc_travel_mm(c->corner_odo, c->seg_start_apex_odo);
                        segment_route_record_length(route, route->active_idx, measured);
                        c->exit_heading_mdeg = pose_wrap_mdeg(c->origin_heading_mdeg + seg->exit_heading_mdeg);
                        cc_advance_segment(c, route, in, c->corner_odo, 0);
                    }
                } else if (range_min < CTRL_TURN_LATE_MM) {
                    cc_fail(c, UNIFIED_FAULT_BRAKING_WINDOW, in);
                    goto emit;
                } else if (range_min <= CTRL_TURN_LEAD_MM &&
                           (!fresh || actual_mps > v_turn + 0.14f)) {
                    target_mps = 0.f;
                    omega = 0.f;
                } else if (fresh && range_mm <= CTRL_TURN_LEAD_MM && in->yaw_valid && actual_mps >= -0.05f) {
                    const int measured = cc_travel_mm(c->corner_odo, c->seg_start_apex_odo);
                    segment_route_record_length(route, route->active_idx, measured);
                    c->turn_dir = turn_sign;
                    c->pivot_start_heading_mdeg = in->heading_mdeg;
                    c->entry_heading_mdeg = c->ref_heading_mdeg;
                    c->exit_heading_mdeg = pose_wrap_mdeg(c->origin_heading_mdeg + seg->exit_heading_mdeg);
                    cc_enter(c, UNIFIED_PIVOT, in);
                }
            }
        }
    }

    if (c->phase == UNIFIED_ARC) {
        mix_target = 1.f;
        c->s_in_arc_mm += fmaxf(0.f, actual_mps * 1000.f * dt_s);
        float arc_len_mm = 0.f, kappa = 0.f, h_off = 0.f;
        const float preview_mm = cc_clip(actual_mps * 10.f, 3.f, 24.f);
        segment_route_eval_arc(seg, c->s_in_arc_mm + preview_mm, &arc_len_mm, &kappa, &h_off);
        const float tau = COURSE_VEL_TAU_BASE_S +
                          COURSE_VEL_TAU_SPAN_S * cc_clip((actual_mps - 0.6f) / 2.3f, 0.f, 1.f);
        const float yaw_ff = kappa * actual_mps;
        const float body_lead = atanf(tau * yaw_ff);
        const float ref_heading = pose_radians(c->entry_heading_mdeg) + h_off;
        const float cur_heading = pose_radians(in->heading_mdeg);
        const float heading_err = cc_wrap_rad(ref_heading - cur_heading);
        omega = cc_clip(yaw_ff + 12.f * (heading_err + body_lead), -18.f, 18.f);

        const float progress = arc_len_mm > 1.f ? (c->s_in_arc_mm / arc_len_mm) : 1.f;
        const float exit_err = cc_wrap_rad(pose_radians(c->exit_heading_mdeg) - cur_heading);
        omega = cc_settle_yaw(exit_err, yaw_rate, c->turn_dir, omega, progress);
        target_mps = fminf(target_mps, 0.001f * (float)seg->corner_speed_mm_s);

        if (progress >= 0.65f && fabsf(exit_err) <= 0.42f) {
            cc_exit_hint(c, seg, route->active_idx + 1, in, &out.search_bend, &out.exit_near_hint, &out.exit_far_hint);
            if (out.search_bend) {
                omega = cc_clip(omega + cc_exit_vision_steer(c, route, in, actual_mps, dt_s, 1), -18.f, 18.f);
            }
        }
        if (progress >= 1.f || (progress >= 0.68f && fabsf(exit_err) <= COURSE_EXIT_HEADING_RAD &&
                                fabsf(yaw_rate) <= COURSE_EXIT_YAW_RAD_S)) {
            cc_enter(c, UNIFIED_EXIT, in);
        } else if ((in->now_ms - c->phase_start_ms) >= CTRL_TURN_LIMIT_MS) {
            cc_fail(c, UNIFIED_FAULT_TURN_LIMIT, in);
            goto emit;
        }
    } else if (c->phase == UNIFIED_PIVOT) {
        mix_target = 1.f;
        const int error_mdeg = pose_wrap_mdeg(c->exit_heading_mdeg - in->heading_mdeg);
        const int remaining_mdeg = c->turn_dir * error_mdeg;
        const int turned_mdeg = c->turn_dir * pose_wrap_mdeg(in->heading_mdeg - c->pivot_start_heading_mdeg);
        const int travel_mm = cc_travel_mm(in->odo, c->phase_start_odo);
        if ((in->now_ms - c->phase_start_ms) >= CTRL_TURN_LIMIT_MS ||
            travel_mm < -8 || travel_mm > CTRL_TURN_LIMIT_MM ||
            remaining_mdeg < -27000 || turned_mdeg < -27000) {
            cc_fail(c, UNIFIED_FAULT_TURN_LIMIT, in);
            goto emit;
        }
        target_mps = fminf(target_mps, 0.650f);
        if (!in->yaw_valid) {
            target_mps = 0.f;
            omega = 0.f;
        } else {
            const float forward_rate = fmaxf(0.f, (float)c->turn_dir * yaw_rate);
            const float predicted = pose_radians(remaining_mdeg) - COURSE_EXIT_PREDICTION_S * forward_rate;
            omega = (float)c->turn_dir * cc_clip(8.f * predicted, -2.4f, 8.2f);
            if (turned_mdeg >= 60000 && abs(error_mdeg) <= 16000 && fabsf(yaw_rate) <= 1.57f) {
                cc_exit_hint(c, seg, route->active_idx + 1, in, &out.search_bend, &out.exit_near_hint, &out.exit_far_hint);
                if (out.search_bend) {
                    (void)cc_exit_vision_steer(c, route, in, actual_mps, dt_s, 1);
                }
            }
            if (turned_mdeg >= 60000 && abs(error_mdeg) <= 7500 &&
                fabsf(predicted) <= 0.131f && fabsf(yaw_rate) <= 0.785f) {
                cc_enter(c, UNIFIED_EXIT, in);
            }
        }
    } else if (c->phase == UNIFIED_EXIT) {
        const int travel_mm = cc_travel_mm(in->odo, c->phase_start_odo);
        const float exit_err = cc_wrap_rad(pose_radians(c->exit_heading_mdeg) - pose_radians(in->heading_mdeg));
        if ((in->now_ms - c->phase_start_ms) >= CTRL_EXIT_LIMIT_MS ||
            travel_mm < -8 || travel_mm > CTRL_EXIT_LIMIT_MM || fabsf(exit_err) > 0.47f) {
            cc_fail(c, UNIFIED_FAULT_EXIT_LIMIT, in);
            goto emit;
        }
        const float settling = cc_clip(fmaxf(fabsf(exit_err) / 0.14f, fabsf(yaw_rate) / 1.7f), 0.f, 1.f);
        mix_target = settling * 0.65f;
        cc_exit_hint(c, seg, route->active_idx + 1, in, &out.search_bend, &out.exit_near_hint, &out.exit_far_hint);
        omega = cc_clip(5.f * (exit_err - COURSE_EXIT_PREDICTION_S * yaw_rate) +
                        cc_exit_vision_steer(c, route, in, actual_mps, dt_s, out.search_bend),
                        -12.f, 12.f);
        omega = cc_settle_yaw(exit_err, yaw_rate, c->turn_dir, omega, 1.1f);

        const float recovery = seg->dist_source >= SEG_DIST_LEARNED
                               ? fmaxf(0.45f, 0.001f * (float)seg->corner_speed_mm_s)
                               : 0.450f;
        const int steady = in->yaw_valid && fabsf(exit_err) <= COURSE_EXIT_HEADING_RAD &&
                           fabsf(yaw_rate) <= COURSE_EXIT_YAW_RAD_S;
        float cap = recovery;
        float accel = COURSE_EXIT_EARLY_ACCEL_MPS2;
        if (steady && c->exit_frames == 1) {
            cap = fminf(speed_cap_mps, 1.25f * recovery);
            if (cap < 0.700f && seg->dist_source < SEG_DIST_LEARNED) cap = 0.700f;
        } else if (steady && c->exit_frames >= 2 && c->exit_near_measured) {
            cap = speed_cap_mps;
            accel = COURSE_EXIT_ACCEL_MPS2;
            c->exit_released = 1;
        }
        /* Next-bend brake ceiling during short link straights. */
        if (route->active_idx + 1 < route->count) {
            const RouteSegment *next = &route->segments[route->active_idx + 1];
            if (next->dist_source >= SEG_DIST_PHOTO_EST && next->length_mm > 0) {
                const float to_next_mm = (float)(next->length_mm - travel_mm) - actual_mps * 50.f;
                const float next_end = 0.001f * (float)next->corner_speed_mm_s;
                const float brk = cc_brake_speed(next_end, to_next_mm, in->brake_mps2);
                if (brk < cap) cap = brk;
            }
        }
        target_mps = fminf(cap, c->speed_mps + accel * dt_s);
        if (!in->yaw_valid) {
            target_mps = 0.f;
            omega = 0.f;
        }

        const int clean_straight = steady && in->fresh_line && in->view.valid == 1 &&
                                   in->view.support >= 42 && in->view.elbow_y < 0 &&
                                   in->view.side_y < 0 && abs(in->view.near_x - in->view.far_x) < 9;
        if ((steady && c->exit_frames >= 2 && c->exit_near_measured) ||
            (travel_mm > 200 && clean_straight)) {
            int next_apex = in->odo;
            if (seg->dist_source >= SEG_DIST_LEARNED) {
                const int rad_mm = seg->turn_radius_mm > 0 ? seg->turn_radius_mm : SEGMENT_DEFAULT_RADIUS_MM;
                next_apex = in->odo - cc_mm_to_counts(rad_mm);
            } else if (c->corner_odo_valid) {
                next_apex = c->corner_odo;
            }
            c->last_line_ms = in->now_ms;
            cc_advance_segment(c, route, in, next_apex, 1);
        }
    } else if (c->phase == UNIFIED_TERMINAL) {
        if ((in->now_ms - c->last_line_ms) > CTRL_LINE_LOST_MS) {
            cc_fail(c, UNIFIED_FAULT_NO_LINE, in);
            goto emit;
        }
        omega = cc_straight_yaw_rad_s(c, in);
        const int target_dist = seg->length_mm > 0 ? seg->length_mm : 2556;
        const int traveled_mm = cc_travel_mm(in->odo, c->seg_start_apex_odo);
        const int remaining_mm = target_dist - traveled_mm;
        const int speed_mm_s = (int)(actual_mps * 1000.f + 0.5f);
        if (remaining_mm < -CTRL_STOP_OVERRUN_MM ||
            (remaining_mm < -CTRL_STOP_TOL_MM && abs(speed_mm_s) <= 90)) {
            cc_fail(c, UNIFIED_FAULT_STOP_LIMIT, in);
            goto emit;
        }
        if (abs(remaining_mm) <= CTRL_STOP_TOL_MM && abs(speed_mm_s) <= 90) {
            c->speed_mps = 0.f;
            cc_enter(c, UNIFIED_PARKED, in);
            goto emit;
        }
        const float lag_mm = fmaxf(0.f, actual_mps) * 60.f;
        const float stop_cap = cc_brake_speed(0.f, (float)remaining_mm - 17.5f - lag_mm, in->brake_mps2);
        if (stop_cap < target_mps) target_mps = stop_cap;
    }

    /* Smooth speed & turn_mix transitions, populate ChassisTarget output. */
    const float mix_step = dt_s / COURSE_TURN_MIX_S;
    c->turn_mix += cc_clip(mix_target - c->turn_mix, -mix_step, mix_step);
    const float max_accel = c->phase == UNIFIED_EXIT ? COURSE_EXIT_ACCEL_MPS2 : in->accel_mps2;
    if (target_mps > c->speed_mps + max_accel * dt_s) {
        target_mps = c->speed_mps + max_accel * dt_s;
    }

    const float wheel_max_mps = in->max_wheel_rps * wheel_circ_m;
    const float max_yaw = fmaxf(0.f, fminf(target_mps, wheel_max_mps - target_mps)) /
                          COURSE_HALF_TRACK_M;
    omega = cc_clip(omega, -max_yaw, max_yaw);
    const float raw_slope = cc_clip((omega - c->prev_yaw_goal) / dt_s, -160.f, 160.f);
    c->yaw_slope += (raw_slope - c->yaw_slope) * dt_s / (0.012f + dt_s);
    c->prev_yaw_goal = omega;

    const float prev_rps = c->speed_mps / wheel_circ_m;
    const float next_rps = target_mps / wheel_circ_m;
    c->speed_mps = target_mps;

    out.chassis.target_rps = next_rps;
    out.chassis.accel_rps2 = cc_clip((next_rps - prev_rps) / dt_s, -400.f, 500.f);
    out.chassis.yaw_goal = omega;
    out.chassis.yaw_slope = c->yaw_slope;
    out.chassis.turn_mix = c->turn_mix;
    const int is_turn = c->phase == UNIFIED_PIVOT || c->phase == UNIFIED_ARC;
    out.chassis.breakaway_left = is_turn ? (c->turn_dir >= 0 ? 90 : 150) : 110;
    out.chassis.breakaway_right = is_turn ? (c->turn_dir >= 0 ? 150 : 90) : 135;

#if MYGO_ENABLE_DRS
    if (c->phase == UNIFIED_STRAIGHT && seg->dist_source >= SEG_DIST_LEARNED && seg->length_mm > 0) {
        const int traveled_mm = cc_travel_mm(in->odo, c->seg_start_apex_odo);
        const int to_bend = seg->length_mm - traveled_mm;
        if (traveled_mm > COURSE_DRS_EXIT_MM && to_bend > COURSE_DRS_LEAD_MM) {
            out.drs_eligible = 1;
        }
    }
#endif

emit:
    out.phase = c->phase;
    out.fault = c->fault;
    out.segment_idx = route ? route->active_idx : 0;
    out.ref_heading_mdeg = c->ref_heading_mdeg;
    out.turn_dir = c->turn_dir;
    out.save_map_ready = (route && route->map_dirty && c->phase == UNIFIED_PARKED) ? 1 : 0;
    return out;
}
