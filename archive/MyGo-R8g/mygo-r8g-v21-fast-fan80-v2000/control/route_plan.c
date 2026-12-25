/**
 * @file route_plan.c
 * @brief 通用表驱动路线执行引擎实现。
 */
#include "route_plan.h"
#include "camera_geom.h"
#include "control_math.h"
#include <stddef.h>

#include "route_tables.inc"

/* 计算带环绕的最小角度误差 [-180000, +180000] mdeg */
static int wrap_heading_error_mdeg(int current_mdeg, int target_mdeg)
{
    int diff = (current_mdeg - target_mdeg) % 360000;
    if (diff > 180000) diff -= 360000;
    if (diff < -180000) diff += 360000;
    return diff;
}

/* ==================== 公开路线接口实现 ==================== */

void route_plan_init(RoutePlanState *st, const RouteStep *steps, int count,
                     int start_odo, int start_heading_mdeg)
{
    st->steps = steps;
    st->count = count;
    st->step_idx = 0;
    st->step_start_odo = start_odo;
    st->step_start_heading_mdeg = start_heading_mdeg;
    st->executing_turn = 0;
    st->cand_frames = 0;
    st->last_cand_cy = -1;
    st->finished = 0;
    st->photo = (RoutePhotoState){0};
    st->photo.origin_heading_mdeg = wrap_heading_error_mdeg(start_heading_mdeg, 0);
    st->photo.reference_heading_mdeg = st->photo.origin_heading_mdeg;
    st->photo.terminal_origin_odo = start_odo;
    st->photo.terminal_ready = 1; /* 独立 ROUTE_STOP 测试步骤直接以起点作为停距计量基准 */
}

const RouteStep *route_plan_current(const RoutePlanState *st)
{
    if (!st || !st->steps || st->step_idx < 0 || st->step_idx >= st->count) {
        return 0;
    }
    return &st->steps[st->step_idx];
}

int route_plan_in_window(const RoutePlanState *st, int odo)
{
    const RouteStep *cur = route_plan_current(st);
    if (!cur) return 0;
    /* 当无场地先验距离 (dist_mm <= 0) 时，允许在任意里程由视觉+臂延伸判定触发 */
    if (cur->dist_mm <= 0) return 1;

    int travel = odo - st->step_start_odo;
    int lo = mygo_mm_to_counts(cur->dist_mm - cur->window_before_mm);
    int hi = mygo_mm_to_counts(cur->dist_mm + cur->window_after_mm);
    if (lo < 0) lo = 0;
    return travel >= lo && travel <= hi;
}

int route_plan_update(RoutePlanState *st, const JunctionView *jv, int odo,
                      int heading_mdeg, int dt_ms,
                      int *out_action, int *out_target_heading_mdeg)
{
    (void)dt_ms;
    const RouteStep *cur = route_plan_current(st);
    if (!cur || st->finished) {
        if (out_action) *out_action = ROUTE_STOP;
        return 0;
    }

    if (out_action) *out_action = st->executing_turn ? cur->action : ROUTE_STRAIGHT;
    if (out_target_heading_mdeg) *out_target_heading_mdeg = cur->target_heading_mdeg;

    /* 1. 终步 ROUTE_STOP：有里程先验时按 dist_mm 停车，否则立即标记停车 */
    if (cur->action == ROUTE_STOP) {
        if (cur->dist_mm <= 0 || odo - st->step_start_odo >= mygo_mm_to_counts(cur->dist_mm)) {
            st->finished = 1;
            if (out_action) *out_action = ROUTE_STOP;
            return 1;
        }
        return 0;
    }

    /* 2. 正在执行转向：按标准航向角收敛到目标航向 ±18° 完成转向并推进下一步 */
    if (st->executing_turn) {
        int err = wrap_heading_error_mdeg(heading_mdeg, cur->target_heading_mdeg);
        int delta_turn = magnitude_i(wrap_heading_error_mdeg(heading_mdeg, st->step_start_heading_mdeg));
        if (cur->action == ROUTE_STRAIGHT ||
            (delta_turn >= 65000 && magnitude_i(err) <= 18000)) {
            st->executing_turn = 0;
            st->cand_frames = 0;
            st->last_cand_cy = -1;
            st->step_idx++;
            st->step_start_odo = odo;
            st->step_start_heading_mdeg = heading_mdeg;
            cur = route_plan_current(st);
            if (cur && cur->action == ROUTE_STOP && cur->dist_mm <= 0) {
                st->finished = 1;
                if (out_action) *out_action = ROUTE_STOP;
            } else if (out_action) {
                *out_action = ROUTE_STRAIGHT;
            }
            return 1;
        }
        return 0;
    }

    /* 3. 寻口与直穿状态：窗口外完全屏蔽路口误触发，保护元件区间 */
    if (!route_plan_in_window(st, odo)) {
        st->cand_frames = 0;
        st->last_cand_cy = -1;
        return 0;
    }

    /* 若已有里程先验且达到窗口后沿仍未通过视觉确认，对 ROUTE_STRAIGHT 自动推进下一步 */
    if (cur->dist_mm > 0 && cur->action == ROUTE_STRAIGHT &&
        odo - st->step_start_odo >= mygo_mm_to_counts(cur->dist_mm)) {
        st->cand_frames = 0;
        st->last_cand_cy = -1;
        st->step_idx++;
        st->step_start_odo = odo;
        st->step_start_heading_mdeg = heading_mdeg;
        return 1;
    }

    /* 4. 视觉多帧下移确认：端口匹配 expected_ports 且 cy 随车辆前进单调下移（递增） */
    int required_port = (cur->action == ROUTE_LEFT) ? PORT_LEFT :
                        (cur->action == ROUTE_RIGHT) ? PORT_RIGHT : 0;
    int matched = jv && jv->detected &&
                  ((jv->ports & cur->expected_ports) == cur->expected_ports) &&
                  (!required_port || (jv->ports & required_port)) &&
                  !(jv->ports & cur->forbidden_ports);

    if (matched) {
        if (st->cand_frames == 0 || jv->cy >= st->last_cand_cy) {
            st->cand_frames++;
            st->last_cand_cy = jv->cy;
        } else {
            st->cand_frames = 1;
            st->last_cand_cy = jv->cy;
        }
        if (st->cand_frames >= 2 && jv->cy >= 52) {
            st->cand_frames = 0;
            st->last_cand_cy = -1;
            if (cur->action == ROUTE_STRAIGHT) {
                /* 直穿路口：直接推进至下一步，避免反复匹配同一十字路口 */
                st->step_idx++;
                st->step_start_odo = odo;
                st->step_start_heading_mdeg = heading_mdeg;
            } else {
                st->executing_turn = 1;
                st->step_start_odo = odo;
                st->step_start_heading_mdeg = heading_mdeg;
                if (out_action) *out_action = cur->action;
            }
            return 1;
        }
    } else {
        st->cand_frames = 0;
        st->last_cand_cy = -1;
    }
    return 0;
}


/* 照片路线分段状态机参数（供主机测试与默认标定使用；实车制动减速度与滞后裕量需台架滑行复核） */
enum {
    PHOTO_FRAME_AGE_MS = 135,
    PHOTO_CORNER_PAIR_MS = 180,
    PHOTO_CORNER_HISTORY_MS = 240,
    PHOTO_CORNER_AGREE_MM = 40,
    PHOTO_STRAIGHT_SITE_MARGIN_MM = 20, /* 定位误差之外留给同一岔口的抖动余量 */
    PHOTO_STRAIGHT_NEAR_MM = 100,       /* 近邻候选需要额外的前向无路证据 */
    PHOTO_STRAIGHT_LOCK_RANGE_MM = 160,
    PHOTO_STRAIGHT_HANDOFF_MM = 35,     /* 接近岔心时交接下一步，保留近邻弯的相机视距 */
    PHOTO_STRAIGHT_LIMIT_MS = 650,
    PHOTO_STRAIGHT_LIMIT_MM = 180,
    PHOTO_CAPTURE_HEADING_MDEG = 25000,
    PHOTO_CORNER_MAX_RANGE_MM = 550,
    PHOTO_CORNER_MAX_ERROR_MM = 80,
    PHOTO_TURN_LATE_MM = 35,
    PHOTO_APPROACH_LIMIT_MS = 1500,
    PHOTO_APPROACH_LIMIT_MM = 580,
    PHOTO_TURN_LIMIT_MS = 1200,

    PHOTO_PREDICTION_MS = 50,
    PHOTO_SETTLE_ANGLE_MDEG = 7500,
    PHOTO_SETTLE_RATE_MDEG_S = 45000,
    PHOTO_OVERTURN_MDEG = 27000,
    PHOTO_RECOVERY_LIMIT_MS = 700,
    PHOTO_RECOVERY_LIMIT_MM = 260,
    PHOTO_EXIT_AGE_TRAVEL_MM = 100,
    PHOTO_EXIT_ANGLE_MDEG = 16000,
    PHOTO_EXIT_AGREE_MDEG = 8000,
    PHOTO_EXIT_PAIR_MS = 180,
    PHOTO_NEXT_BRAKE_MS = 150,
    PHOTO_STOP_TOL_MM = 35,
    PHOTO_STOP_SPEED_MM_S = 90,
    PHOTO_STOP_OVERRUN_MM = 80
};

/* 兼容 32 位无符号计数回卷的大小比较（要求两次间隔小于半量程） */
static int photo_after(uint32_t value, uint32_t previous)
{
    uint32_t delta = value - previous;
    return delta && delta < UINT32_C(0x80000000);
}

static int photo_recent(uint32_t now, uint32_t captured, uint32_t uncertainty)
{
    return uncertainty <= PHOTO_FRAME_AGE_MS &&
           now - captured <= PHOTO_FRAME_AGE_MS - uncertainty;
}

static int lower_speed(int limit, int next_limit)
{
    return limit < next_limit ? limit : next_limit;
}

static void photo_phase(RoutePhotoState *p, enum RoutePhotoPhase phase,
                        enum RoutePhotoReason reason, const RoutePhotoInput *in)
{
    p->phase = phase;
    p->reason = reason;
    p->phase_start_ms = in->now_ms;
    p->phase_start_odo = in->odo;
}

void route_plan_submit_photo(RoutePlanState *st, const RoutePhotoObservation *obs)
{
    RoutePhotoState *p = &st->photo;
    if (obs->step_idx != st->step_idx || p->phase >= PHOTO_PARKED) return;
    if (p->have_frame && (!photo_after(obs->frame_seq, p->last_frame_seq) ||
                          !photo_after(obs->captured_ms, p->last_capture_ms))) return;
    if (p->pending && (!photo_after(obs->frame_seq, p->observation.frame_seq) ||
                       !photo_after(obs->captured_ms, p->observation.captured_ms))) return;
    p->observation = *obs;
    p->pending = 1;
}

static const RoutePhotoObservation *photo_take_observation(RoutePlanState *st, uint32_t now)
{
    RoutePhotoState *p = &st->photo;
    const RoutePhotoObservation *obs = &p->observation;
    if (!p->pending) return 0;
    p->pending = 0;
    if (obs->step_idx != st->step_idx || photo_after(obs->captured_ms, now)) return 0;
    p->have_frame = 1;
    p->last_frame_seq = obs->frame_seq;
    p->last_capture_ms = obs->captured_ms;
    return photo_recent(now, obs->captured_ms, obs->uncertainty_ms) ? obs : 0;
}

enum PhotoJunctionMatch {
    PHOTO_JUNCTION_UNCERTAIN,
    PHOTO_JUNCTION_MATCH,
    PHOTO_JUNCTION_CONFLICT
};

static int photo_junction_observable(const RoutePhotoObservation *obs)
{
    return obs && obs->junction.detected && obs->junction_range_mm > 0 &&
           obs->junction_range_mm <= PHOTO_CORNER_MAX_RANGE_MM &&
           obs->junction_error_mm >= 0 && obs->junction_error_mm <= PHOTO_CORNER_MAX_ERROR_MM;
}

static enum PhotoJunctionMatch photo_junction_match(const RouteStep *step,
                                                     const RoutePhotoObservation *obs)
{
    if (!step || step->action == ROUTE_STOP || !photo_junction_observable(obs))
        return PHOTO_JUNCTION_UNCERTAIN;
    int required = PORT_DOWN;
    if (step->action == ROUTE_LEFT) required |= PORT_LEFT;
    if (step->action == ROUTE_RIGHT) required |= PORT_RIGHT;
    if (step->action == ROUTE_STRAIGHT) required |= PORT_UP;
    required |= step->expected_ports;
    if ((obs->junction.ports & step->forbidden_ports) || (obs->junction.clear_ports & required))
        return PHOTO_JUNCTION_CONFLICT;
    if ((obs->junction.ports & required) != required ||
        (obs->junction.clear_ports & step->forbidden_ports) != step->forbidden_ports)
        return PHOTO_JUNCTION_UNCERTAIN;
    return PHOTO_JUNCTION_MATCH;
}

int route_photo_next_matches(const RoutePlanState *st,const RoutePhotoObservation *obs)
{
    return st->steps && st->step_idx+1 < st->count &&
           photo_junction_match(&st->steps[st->step_idx+1],obs) == PHOTO_JUNCTION_MATCH;
}

/* At a plain crossing the same L/R mask can match two different roads. The
 * race card may explicitly request a repeat; otherwise avoid re-entering a
 * straight already traversed in this direction. These are onboard estimates. */
static int repeats_exit(const RoutePhotoState *p,const RouteStep *step,const RoutePhotoObservation *obs)
{
    const int cross = PORT_DOWN|PORT_UP|PORT_LEFT|PORT_RIGHT;
    if (obs->junction.ports != cross || step->expected_ports == cross ||
        (step->action != ROUTE_LEFT && step->action != ROUTE_RIGHT)) return 0;
    float heading = (p->origin_heading_mdeg + step->target_heading_mdeg)*.00001745329252f;
    float c = cosf(heading), s = sinf(heading);
    for (unsigned i=0; i<p->leg_count; ++i) {
        float dx = p->driven_legs[i].x1-p->driven_legs[i].x0;
        float dy = p->driven_legs[i].y1-p->driven_legs[i].y0;
        float length = dx*c+dy*s;
        if (length < 180.f || fabsf(dy*c-dx*s) > length*.25f) continue;
        float x=obs->junction_x_mm-p->driven_legs[i].x0;
        float y=obs->junction_y_mm-p->driven_legs[i].y0;
        float along=x*c+y*s;
        float side=y*c-x*s - (dy*c-dx*s)*along/length;
        if (along>=-50.f && along<length-120.f && fabsf(side)<=95.f) return 1;
    }
    return 0;
}

static void remember_leg(RoutePhotoState *p)
{
    if (p->have_leg_start && p->leg_count < sizeof(p->driven_legs)/sizeof(p->driven_legs[0])) {
        unsigned i=p->leg_count++;
        p->driven_legs[i].x0=p->leg_start_x;
        p->driven_legs[i].y0=p->leg_start_y;
        p->driven_legs[i].x1=p->corner_x_mm;
        p->driven_legs[i].y1=p->corner_y_mm;
    }
    p->have_leg_start=1;
    p->leg_start_x=p->corner_x_mm;
    p->leg_start_y=p->corner_y_mm;
}

static void photo_corner_observation(RoutePlanState *st, const RouteStep *step,
                                     const RoutePhotoInput *in, const RoutePhotoObservation *obs)
{
    RoutePhotoState *p = &st->photo;
    if (!photo_junction_observable(obs) ||
        magnitude_i(wrap_heading_error_mdeg(obs->capture_heading_mdeg,
                                           p->reference_heading_mdeg)) > PHOTO_CAPTURE_HEADING_MDEG ||
        vm_travel_mm(in->odo, obs->capture_odo) < -6) return;

    /* A confirmed turn is carried through the camera's near clipping zone. */
    int clip_range_mm = (int)lroundf(1000.f * car_model.radius) + 60;
    int clipped = step->action != ROUTE_STRAIGHT && p->corner_frames >= 2 && p->corner_strong &&
                  vm_travel_mm(p->corner_odo,in->odo) <= clip_range_mm;
    int center_odo = obs->capture_odo + mygo_mm_to_counts(obs->junction_range_mm);
    if (!route_plan_in_window(st, center_odo)) return;
    enum PhotoJunctionMatch match = photo_junction_match(step, obs);
    if (match == PHOTO_JUNCTION_MATCH && repeats_exit(p,step,obs)) match = PHOTO_JUNCTION_CONFLICT;
    if (p->passed_straight) {
        int separation = vm_travel_mm(center_odo, p->passed_straight_odo);
        int site_error = p->passed_straight_error_mm + obs->junction_error_mm + PHOTO_STRAIGHT_SITE_MARGIN_MM;
        /* 位置仍可能重叠时按旧岔口处理。近邻弯初次确认还需强观测证明此处前向无路。
         * 矛盾或不完整的观测仍交由同一候选的复核逻辑处理。 */
        if (separation <= site_error ||
            (match == PHOTO_JUNCTION_MATCH && separation <= PHOTO_STRAIGHT_NEAR_MM &&
             (!obs->junction_strong || !(obs->junction.clear_ports & PORT_UP) ||
              (obs->junction.ports & PORT_UP)))) return;
    }
    if (p->straight_locked) {
        int site_error = p->corner_error_mm + obs->junction_error_mm + PHOTO_STRAIGHT_SITE_MARGIN_MM;
        if (match == PHOTO_JUNCTION_CONFLICT &&
            magnitude_i(vm_travel_mm(center_odo, p->corner_odo)) <= site_error)
            photo_phase(p, PHOTO_FAULT, PHOTO_REASON_STRAIGHT_CONFLICT, in);
        return;
    }
    int same_corner = p->corner_frames &&
        magnitude_i(vm_travel_mm(center_odo, p->corner_odo)) <=
            PHOTO_CORNER_AGREE_MM + (p->corner_error_mm + obs->junction_error_mm) / 2;
    if (clipped) {
        /* Finish a conflict pair begun outside the clip zone. A closer strong
         * match may refine the same site within its combined range uncertainty. */
        int pending_pair = match == PHOTO_JUNCTION_CONFLICT && p->conflict_ports &&
                           p->conflict_seq + 1u == obs->frame_seq;
        int closer_match = match == PHOTO_JUNCTION_MATCH && same_corner && obs->junction_strong &&
            obs->junction_range_mm < vm_travel_mm(p->corner_odo,p->corner_capture_odo) &&
            obs->captured_ms - p->corner_capture_ms <= PHOTO_CORNER_PAIR_MS &&
            magnitude_i(vm_travel_mm(center_odo,p->corner_odo)) <= p->corner_error_mm + obs->junction_error_mm;
        if (!pending_pair && !closer_match) return;
    }
    if (match != PHOTO_JUNCTION_MATCH) {
        if (same_corner) {
            /* Preserve a recent paired observation when the next view is partial. */
            if (match == PHOTO_JUNCTION_UNCERTAIN && p->corner_frames >= 2 && p->corner_strong &&
                photo_recent(in->now_ms,p->corner_capture_ms,p->corner_uncertainty_ms)) return;
            int paired_turn = match == PHOTO_JUNCTION_CONFLICT && step->action != ROUTE_STRAIGHT &&
                              p->corner_frames >= 2 && p->corner_strong;
            if (paired_turn) {
                int conflict = (obs->junction.ports & step->forbidden_ports) |
                               ((obs->junction.clear_ports & step->expected_ports) << 4);
                int repeated = p->conflict_ports == conflict && p->conflict_seq + 1u == obs->frame_seq;
                p->conflict_ports = conflict;
                p->conflict_seq = obs->frame_seq;
                if (!repeated) return;
            }
            p->corner_obscured = 1;
            p->alt_corner_frames = 0;
            if (match == PHOTO_JUNCTION_CONFLICT) {
                if (paired_turn && vm_travel_mm(p->corner_odo,in->odo)-p->corner_error_mm <=
                    (int)lroundf(1000.f*car_model.radius)) {
                    photo_phase(p,PHOTO_FAULT,PHOTO_REASON_TURN_CONFLICT,in);
                    return;
                }
                p->corner_frames = 0;
                p->corner_strong = 0;
                photo_phase(p, PHOTO_STRAIGHT, PHOTO_REASON_CANDIDATE_LOST, in);
            }
        }
        return;
    }
    if (p->corner_obscured) {
        if (!same_corner || !p->conflict_ports ||
            !photo_recent(in->now_ms,p->corner_capture_ms,p->corner_uncertainty_ms)) {
            p->corner_frames = 0;
            p->corner_strong = 0;
        }
        p->corner_obscured = 0;
    }
    p->conflict_ports = 0;
    if (p->phase == PHOTO_STRAIGHT) {
        p->alt_corner_frames = 0;
        photo_phase(p, PHOTO_APPROACH, PHOTO_REASON_CANDIDATE, in);
    } else if (p->corner_frames &&
               (!same_corner ||
                vm_travel_mm(obs->capture_odo, p->corner_capture_odo) < -6 ||
                obs->captured_ms - p->corner_capture_ms > PHOTO_CORNER_PAIR_MS)) {
        /* 已双帧强确认的弯口估测在过期前予以锁定；相互矛盾的弱观测或偏移几何不能篡改已锁定的转向窗口 */
        if (p->corner_frames >= 2 && p->corner_strong) return;
        /* 若主候选仅 1 帧仍在跟踪远处弯口，而新候选突然大幅跳近 (>120 mm) 且直落近端危险区，
         * 先写入备用槽要求连续两帧自洽确认，避免近处单帧伪目标抢占并瞬时触发故障 6 */
        int jump_closer_mm = vm_travel_mm(p->corner_odo, center_odo);
        int near_range_min = vm_travel_mm(center_odo, in->odo) - obs->junction_error_mm;
        if (jump_closer_mm > 120 && near_range_min < (int)lroundf(1000.f*car_model.radius)) {
            int alt_agree = p->alt_corner_frames &&
                            obs->captured_ms - p->alt_corner_ms <= PHOTO_CORNER_PAIR_MS &&
                            magnitude_i(vm_travel_mm(center_odo, p->alt_corner_odo)) <=
                                PHOTO_CORNER_AGREE_MM + obs->junction_error_mm;
            if (!alt_agree) {
                p->alt_corner_odo = center_odo;
                p->alt_corner_ms = obs->captured_ms;
                p->alt_corner_frames = 1;
                return;
            }
            p->corner_frames = 1;
            p->corner_strong = 0;
            p->alt_corner_frames = 0;
        } else {
            p->corner_frames = 0;
            p->corner_strong = 0;
            p->alt_corner_frames = 0;
        }
    } else {
        p->alt_corner_frames = 0;
    }
    p->next_brake = 0;
    p->corner_frame_seq = obs->frame_seq;
    p->corner_odo = center_odo;
    p->corner_x_mm = obs->junction_x_mm;
    p->corner_y_mm = obs->junction_y_mm;
    p->corner_capture_odo = obs->capture_odo;
    p->corner_capture_ms = obs->captured_ms;
    p->corner_uncertainty_ms = obs->uncertainty_ms;
    p->corner_error_mm = obs->junction_error_mm;
    p->corner_strong |= !!obs->junction_strong;
    if (p->corner_frames < 2) ++p->corner_frames;
}

static void photo_advance(RoutePlanState *st, const RoutePhotoInput *in, int from_turn)
{
    RoutePhotoState *p = &st->photo;
    st->executing_turn = 0;
    st->step_start_odo = in->odo;
    st->step_start_heading_mdeg = in->heading_mdeg;
    ++st->step_idx;
    p->completed_turns += from_turn;
    p->passed_straight = !from_turn;
    p->conflict_ports = 0;
    p->passed_straight_odo = p->corner_odo;
    p->passed_straight_error_mm = p->corner_error_mm;
    p->straight_locked = 0;
    p->corner_frames = 0;
    p->corner_strong = 0;
    p->corner_obscured = 0;
    p->alt_corner_frames = 0;
    p->reference_heading_mdeg = p->exit_heading_mdeg;
    const enum RoutePhotoReason reason = from_turn ? PHOTO_REASON_EXIT_CONFIRMED : PHOTO_REASON_STRAIGHT_PASSED;
    const RouteStep *next = route_plan_current(st);
    if (!next) {
        photo_phase(p, PHOTO_FAULT, PHOTO_REASON_ROUTE_INVALID, in);
    } else if (next->action == ROUTE_STOP) {
        p->terminal_ready = !from_turn || (in->exit_progress_valid &&
                             in->exit_progress_mm >= -(int)lroundf(1000.f*car_model.radius) &&
                             in->exit_progress_mm <= (int)(1000.f * (1.5708f*car_model.radius + vm_turn_speed()*.30f)) + PHOTO_RECOVERY_LIMIT_MM);
        p->terminal_origin_odo = in->odo;
        p->terminal_projection_mm = from_turn ? in->exit_progress_mm : 0;
        photo_phase(p, PHOTO_TERMINAL, reason, in);
    } else {
        photo_phase(p, PHOTO_STRAIGHT, reason, in);
    }
}

static int photo_heading_request(int error_mdeg, int yaw_mdeg_s)
{
    return bound(5 * (error_mdeg - yaw_mdeg_s * PHOTO_PREDICTION_MS / 1000),
                 -125000, 125000);
}

static void photo_cross_straight(RoutePlanState *st, const RouteStep *step,
                                 const RoutePhotoInput *in, RoutePhotoCommand *out)
{
    RoutePhotoState *p = &st->photo;
    int travel = vm_travel_mm(in->odo, p->phase_start_odo);
    int range = vm_travel_mm(p->corner_odo, in->odo);
    if (travel < -8 || travel > PHOTO_STRAIGHT_LIMIT_MM ||
        in->now_ms - p->phase_start_ms >= PHOTO_STRAIGHT_LIMIT_MS ||
        range < -p->corner_error_mm) {
        photo_phase(p, PHOTO_FAULT, PHOTO_REASON_STRAIGHT_LIMIT, in);
        return;
    }

    /* 路口框线淡出后仍需新鲜的循线观测和有效惯导，才允许继续移动或交接。 */
    if (!in->line_valid || !in->yaw_valid || in->speed_mm_s < -50) {
        out->mean_mm_s = 0;
        out->yaw_ref_mdeg_s = 0;
        return;
    }
    int error = wrap_heading_error_mdeg(p->reference_heading_mdeg, in->heading_mdeg);
    if (magnitude_i(error) > PHOTO_EXIT_ANGLE_MDEG) {
        int line_request = in->line_yaw_ref_mdeg_s;
        int heading_request = photo_heading_request(error, in->yaw_mdeg_s);
        out->mean_mm_s = lower_speed(out->mean_mm_s, (int)(1000.f*vm_turn_speed()));
        out->yaw_ref_mdeg_s = bound(heading_request + bound(line_request,-45000,45000)/2,
                                    -125000,125000);
        /* A confirmed through-road may hand off while the car is correcting
           toward it. A contrary line, or a heading outside the observation
           envelope, must not advance the route counter. */
        if (magnitude_i(error) > PHOTO_CAPTURE_HEADING_MDEG ||
            (error > 0 ? line_request <= 0 : line_request >= 0)) {
            out->mean_mm_s = magnitude_i(error) > PHOTO_CAPTURE_HEADING_MDEG ? 0 :
                             lower_speed(out->mean_mm_s, PHOTO_FALLBACK_MM_S);
            return;
        }
    }
    /* Topology and heading establish a through-crossing. Speed is planned separately. */
    if (range <= PHOTO_STRAIGHT_HANDOFF_MM) {
        p->exit_heading_mdeg = wrap_heading_error_mdeg(p->origin_heading_mdeg + step->target_heading_mdeg, 0);
        photo_advance(st, in, 0);
    }
}

static void photo_approach(RoutePlanState *st, const RouteStep *step,
                           const RoutePhotoInput *in, RoutePhotoCommand *out)
{
    RoutePhotoState *p = &st->photo;
    int range_mm = vm_travel_mm(p->corner_odo, in->odo);
    int range_min = range_mm - p->corner_error_mm;
    int range_max = range_mm + p->corner_error_mm;
    int confirmed = !p->corner_obscured && p->corner_frames >= 2 && p->corner_strong;
    int fresh = photo_recent(in->now_ms, p->corner_capture_ms, p->corner_uncertainty_ms);
    if (p->straight_locked) {
        photo_cross_straight(st, step, in, out);
        return;
    }
    int near_bridge = confirmed && in->yaw_valid &&
        range_mm <= (int)lroundf(1000.f * car_model.radius) + 60 &&
        in->now_ms - p->corner_capture_ms <= 400u;
    int turn_evidence = fresh || near_bridge;
    int local_travel = vm_travel_mm(in->odo, p->phase_start_odo);
    /* A tee can be seen twice before its side arm drops out of the image.
       Carry that measured site only while line, IMU, travel and heading agree.
       Conflicting observations at the same site invalidate it upstream. */
    int since_sighting = vm_travel_mm(in->odo, p->corner_capture_odo);
    int carry_tee = step->action == ROUTE_STRAIGHT && confirmed &&
        in->line_valid && in->yaw_valid && in->speed_mm_s >= -50 &&
        magnitude_i(wrap_heading_error_mdeg(in->heading_mdeg,p->reference_heading_mdeg)) <= PHOTO_CAPTURE_HEADING_MDEG &&
        since_sighting >= 0 && since_sighting <= PHOTO_CORNER_MAX_RANGE_MM &&
        in->now_ms - p->corner_capture_ms < PHOTO_STRAIGHT_LIMIT_MS;
    if (local_travel < -8 || local_travel > PHOTO_APPROACH_LIMIT_MM ||
        in->now_ms - p->phase_start_ms >= PHOTO_APPROACH_LIMIT_MS ||
        (!carry_tee && !near_bridge && in->now_ms - p->corner_capture_ms > PHOTO_CORNER_HISTORY_MS) || range_max < 0) {
        if ((confirmed || (p->conflict_ports && p->corner_frames>=2 && p->corner_strong)) &&
            range_min <= (int)lroundf(1000.f*car_model.radius)) {
            photo_phase(p, PHOTO_FAULT, step->action == ROUTE_STRAIGHT ? PHOTO_REASON_STRAIGHT_LIMIT :
                        PHOTO_REASON_BRAKING_WINDOW, in);
        } else {
            p->corner_frames = 0;
            p->corner_strong = 0;
            p->corner_obscured = 0;
            p->alt_corner_frames = 0;
            photo_phase(p, PHOTO_STRAIGHT, PHOTO_REASON_CANDIDATE_LOST, in);
        }
        return;
    }

    if (step->action == ROUTE_STRAIGHT && confirmed && (fresh || carry_tee) &&
        range_max <= PHOTO_STRAIGHT_LOCK_RANGE_MM) {
        p->straight_locked = 1;
        p->phase_start_ms = in->now_ms;
        p->phase_start_odo = in->odo;
        photo_cross_straight(st, step, in, out);
        return;
    }

    int speed = bound(in->speed_mm_s, 0, 10000);
    if (step->action == ROUTE_STRAIGHT) return;
    int turn_speed = (int)lroundf(1000.f*vm_turn_speed());
    float room = .001f*range_min - car_model.radius;
    int approach = (int)lroundf(1000.f*vm_brake_envelope(room,.001f*speed,.001f*turn_speed,
                                                        .001f*p->corner_uncertainty_ms));
    out->mean_mm_s = lower_speed(out->mean_mm_s,approach);
    if ((!turn_evidence || p->corner_obscured) && range_min <= (int)lroundf(1000.f*car_model.radius)) {
        /* 接近入弯窗口但尚未收到新鲜证据时，先停住车速等待有效帧到来 */
        out->mean_mm_s = 0;
        out->yaw_ref_mdeg_s = 0;
    }
    if (!confirmed || step->action == ROUTE_STRAIGHT) return;

    /* 即使旧帧在两次释放间短暂过期，连续延迟帧仍可相互印证确认位置；但真正下达转弯偏航必须依赖实时新鲜证据 */
    if (range_min < PHOTO_TURN_LATE_MM ||
        (range_min <= (int)lroundf(1000.f*car_model.radius) && !turn_evidence)) {
        p->reason = PHOTO_REASON_BRAKING_WINDOW;
        if (range_min < PHOTO_TURN_LATE_MM) {
            photo_phase(p, PHOTO_FAULT, PHOTO_REASON_BRAKING_WINDOW, in);
        } else {
            out->mean_mm_s = 0;
            out->yaw_ref_mdeg_s = 0;
        }
        return;
    }
    if (!turn_evidence || range_mm > (int)lroundf(1000.f*car_model.radius + speed*car_model.lag) || !in->yaw_valid || in->speed_mm_s < -50 ||
        magnitude_i(wrap_heading_error_mdeg(in->heading_mdeg,
                                           p->reference_heading_mdeg)) > PHOTO_CAPTURE_HEADING_MDEG) return;

    p->direction = step->action == ROUTE_LEFT ? 1 : -1;
    p->preview_count = 0;
    remember_leg(p);
    p->pivot_start_heading_mdeg = in->heading_mdeg;
    p->exit_have_history = 0;
    p->exit_confirmations = 0;
    p->exit_near = 0;
    p->exit_heading_mdeg = wrap_heading_error_mdeg(p->origin_heading_mdeg +
                                                  step->target_heading_mdeg, 0);
    st->executing_turn = 1;
    photo_phase(p, PHOTO_PIVOT, PHOTO_REASON_TURN_ENTER, in);
}

static void photo_exit_observation(RoutePhotoState *p, const RoutePhotoInput *in,
                                    const RoutePhotoObservation *obs, int allow_pair);

static void photo_pivot(RoutePlanState *st, const RoutePhotoInput *in,
                        const RoutePhotoObservation *obs, RoutePhotoCommand *out)
{
    RoutePhotoState *p = &st->photo;
    int error = wrap_heading_error_mdeg(p->exit_heading_mdeg, in->heading_mdeg);
    int remaining = p->direction * error;
    int turned = p->direction * wrap_heading_error_mdeg(in->heading_mdeg, p->pivot_start_heading_mdeg);
    int travel_mm = vm_travel_mm(in->odo, p->phase_start_odo);
    if (in->now_ms - p->phase_start_ms >= PHOTO_TURN_LIMIT_MS || travel_mm < -8 ||
        travel_mm > (int)(1000.f * (1.5708f*car_model.radius + vm_turn_speed()*.30f)) || remaining < -PHOTO_OVERTURN_MDEG ||
        turned < -PHOTO_OVERTURN_MDEG) {
        photo_phase(p, PHOTO_FAULT, PHOTO_REASON_TURN_LIMIT, in);
        return;
    }
    float speed = fminf(.001f*in->cruise_mm_s,vm_turn_speed());
    out->mean_mm_s = (int)lroundf(1000.f*speed);
    out->yaw_ref_mdeg_s = 0;
    if (!in->yaw_valid) { out->mean_mm_s = 0; return; }
    const float rad_per_mdeg = .00001745329252f;
    float predicted_rad = (remaining - p->direction*in->yaw_mdeg_s*car_model.lag)*rad_per_mdeg;
    int predicted = (int)lroundf(predicted_rad/rad_per_mdeg);
    float arc = speed/car_model.radius;
    float close = sqrtf(2.f*car_model.yaw_decel*fabsf(predicted_rad));
    /* A linear terminal band damps the final few degrees of capture. */
    float rate = fminf(arc,fminf(close,12.f*fabsf(predicted_rad)));
    out->yaw_ref_mdeg_s = (int)lroundf(p->direction*copysignf(rate,predicted_rad)/rad_per_mdeg);
    /* 弯道末段提前捕获的远端出弯线可用于预热恢复历史；正式推进路线步仍要求进入 RECOVERY 后再获一次带近端实测的捕获 */
    if (obs && turned >= 60000 && magnitude_i(error) <= PHOTO_EXIT_ANGLE_MDEG &&
        magnitude_i(in->yaw_mdeg_s) <= 2 * PHOTO_SETTLE_RATE_MDEG_S)
        photo_exit_observation(p, in, obs, 0);
    if (turned >= 60000 && magnitude_i(error) <= PHOTO_SETTLE_ANGLE_MDEG &&
        magnitude_i(predicted) <= PHOTO_SETTLE_ANGLE_MDEG &&
        magnitude_i(in->yaw_mdeg_s) <= PHOTO_SETTLE_RATE_MDEG_S) {
        st->executing_turn = 0;
        photo_phase(p, PHOTO_RECOVERY, PHOTO_REASON_TURN_SETTLED, in);
        out->mean_mm_s = lower_speed(out->mean_mm_s, (int)(1000.f*vm_turn_speed()));
    }
}

static int photo_exit_fresh(const RoutePhotoInput *in, uint32_t captured_ms,
                            uint32_t uncertainty_ms, int odo)
{
    int travel_mm = vm_travel_mm(in->odo, odo);
    return photo_recent(in->now_ms, captured_ms, uncertainty_ms) &&
           travel_mm >= -6 && travel_mm <= PHOTO_EXIT_AGE_TRAVEL_MM;
}

static void photo_exit_observation(RoutePhotoState *p, const RoutePhotoInput *in,
                                    const RoutePhotoObservation *obs, int allow_pair)
{
    if (!obs) return;
    int innovation = wrap_heading_error_mdeg(obs->exit_heading_mdeg, p->exit_heading_mdeg);
    int captured_error = wrap_heading_error_mdeg(obs->capture_heading_mdeg, p->exit_heading_mdeg);
    int drift = wrap_heading_error_mdeg(obs->capture_heading_mdeg, in->heading_mdeg);
    if (!obs->exit_far || magnitude_i(captured_error) > PHOTO_EXIT_ANGLE_MDEG ||
        magnitude_i(innovation) > PHOTO_EXIT_ANGLE_MDEG || magnitude_i(drift) > 12000 ||
        !photo_exit_fresh(in, obs->captured_ms, obs->uncertainty_ms, obs->capture_odo)) {
        p->exit_have_history = 0;
        p->exit_confirmations = 0;
        p->exit_near = 0;
        return;
    }

    /* 配对时间窗内的历史几何特征可与新场共同组成双帧确认；而实际加速权限另受 photo_exit_fresh() 新鲜度约束 */
    int separation = vm_travel_mm(obs->capture_odo, p->exit_capture_odo);
    int agrees = allow_pair && p->exit_have_history &&
                 obs->captured_ms - p->exit_capture_ms <= PHOTO_EXIT_PAIR_MS &&
                 separation >= -6 && separation <= PHOTO_EXIT_AGE_TRAVEL_MM &&
                 magnitude_i(wrap_heading_error_mdeg(obs->exit_heading_mdeg,
                             p->exit_observed_heading_mdeg)) <= PHOTO_EXIT_AGREE_MDEG;
    p->exit_have_history = 1;
    p->exit_confirmations = agrees ? bound(p->exit_confirmations + 1, 2, 3) : 1;
    p->exit_near = allow_pair && obs->exit_near;
    p->exit_capture_ms = obs->captured_ms;
    p->exit_uncertainty_ms = obs->uncertainty_ms;
    p->exit_capture_odo = obs->capture_odo;
    p->exit_observed_heading_mdeg = obs->exit_heading_mdeg;
    p->exit_yaw_ref_mdeg_s = obs->exit_yaw_ref_mdeg_s;
}

static void photo_recovery(RoutePlanState *st, const RoutePhotoInput *in,
                           const RoutePhotoObservation *obs, RoutePhotoCommand *out)
{
    RoutePhotoState *p = &st->photo;
    int error = wrap_heading_error_mdeg(p->exit_heading_mdeg, in->heading_mdeg);
    int travel_mm = vm_travel_mm(in->odo, p->phase_start_odo);
    if (in->now_ms - p->phase_start_ms >= PHOTO_RECOVERY_LIMIT_MS || travel_mm < -8 ||
        travel_mm > PHOTO_RECOVERY_LIMIT_MM || magnitude_i(error) > PHOTO_OVERTURN_MDEG) {
        photo_phase(p, PHOTO_FAULT, PHOTO_REASON_EXIT_LIMIT, in);
        return;
    }
    if (p->exit_confirmations && !photo_exit_fresh(in, p->exit_capture_ms,
                                                  p->exit_uncertainty_ms, p->exit_capture_odo)) {
        p->exit_confirmations = 0;
        p->exit_near = 0;
    }
    int steady = in->yaw_valid && magnitude_i(error) <= PHOTO_SETTLE_ANGLE_MDEG &&
                 magnitude_i(in->yaw_mdeg_s) <= PHOTO_SETTLE_RATE_MDEG_S;
    if (obs && !photo_after(p->phase_start_ms, obs->captured_ms))
        photo_exit_observation(p, in, obs, 1);

    const RouteStep *next = st->step_idx+1 < st->count ? &st->steps[st->step_idx+1] : NULL;
    if (steady && obs && next && !photo_after(p->phase_start_ms, obs->captured_ms) &&
        magnitude_i(wrap_heading_error_mdeg(obs->capture_heading_mdeg,p->exit_heading_mdeg)) <= PHOTO_EXIT_ANGLE_MDEG &&
        photo_junction_match(next,obs) == PHOTO_JUNCTION_MATCH) {
        RoutePhotoObservation last = p->preview[0];
        int shift = vm_travel_mm(obs->capture_odo,last.capture_odo);
        int same = p->preview_count && obs->captured_ms-last.captured_ms <= PHOTO_CORNER_PAIR_MS &&
            magnitude_i(shift + obs->junction_range_mm-last.junction_range_mm) <= PHOTO_CORNER_AGREE_MM;
        p->preview_count = same ? 2u : 1u;
        if (same) p->preview[1] = last;
        p->preview[0] = *obs;
        p->next_brake = 1;
        p->next_brake_ms = in->now_ms;
    }
    int paired_node = p->preview_count == 2 && photo_recent(in->now_ms,p->preview[0].captured_ms,p->preview[0].uncertainty_ms) &&
                      p->preview[0].junction_strong && p->preview[1].junction_strong;
    int recovering = steady && p->exit_confirmations;
    int speed = recovering ? in->cruise_mm_s : (int)(1000.f*vm_turn_speed());
    if (p->next_brake && in->now_ms - p->next_brake_ms <= PHOTO_NEXT_BRAKE_MS)
        speed = lower_speed(speed, (int)(1000.f*vm_turn_speed()));
    out->mean_mm_s = in->yaw_valid ? lower_speed(out->mean_mm_s, speed) : 0;
    out->yaw_ref_mdeg_s = in->yaw_valid ? photo_heading_request(error, in->yaw_mdeg_s) : 0;
    if (recovering) out->yaw_ref_mdeg_s += bound(p->exit_yaw_ref_mdeg_s, -90000, 90000);
    /* Three distinct aligned far fields can bridge an occluded near stripe. */
    if (steady && ((p->exit_confirmations >= 2 && (p->exit_near || p->exit_confirmations == 3)) ||
                   (p->exit_capture_ms && in->now_ms - p->exit_capture_ms <= PHOTO_EXIT_PAIR_MS &&
                    paired_node && in->line_valid))) {
        photo_advance(st, in, 1);
        if (paired_node && p->phase == PHOTO_STRAIGHT) {
            photo_corner_observation(st,next,in,&p->preview[1]);
            photo_corner_observation(st,next,in,&p->preview[0]);
        }
    }
}

static void photo_terminal(RoutePlanState *st, const RouteStep *step,
                           const RoutePhotoInput *in, RoutePhotoCommand *out)
{
    RoutePhotoState *p = &st->photo;
    if (step->dist_mm <= 0 || !p->terminal_ready) {
        photo_phase(p, PHOTO_FAULT, PHOTO_REASON_NO_STOP_DISTANCE, in);
        return;
    }
    int progress = p->terminal_projection_mm + vm_travel_mm(in->odo, p->terminal_origin_odo);
    int remaining = step->dist_mm - progress;
    if (remaining < -PHOTO_STOP_OVERRUN_MM ||
        (remaining < -PHOTO_STOP_TOL_MM && magnitude_i(in->speed_mm_s) <= PHOTO_STOP_SPEED_MM_S)) {
        photo_phase(p, PHOTO_FAULT, PHOTO_REASON_STOP_LIMIT, in);
        return;
    }
    if (magnitude_i(remaining) <= PHOTO_STOP_TOL_MM && magnitude_i(in->speed_mm_s) <= PHOTO_STOP_SPEED_MM_S) {
        st->finished = 1;
        photo_phase(p, PHOTO_PARKED, PHOTO_REASON_STOP_REACHED, in);
        return;
    }
    int approach = (int)(1000.f*vm_brake_envelope(.001f*(remaining-PHOTO_STOP_TOL_MM/2),
                                                  .001f*in->speed_mm_s,0.f,0.f));
    out->mean_mm_s = lower_speed(out->mean_mm_s, approach);
    if (!out->mean_mm_s) out->yaw_ref_mdeg_s = 0;
}

RoutePhotoCommand route_plan_tick_photo(RoutePlanState *st, const RoutePhotoInput *in)
{
    RoutePhotoState *p = &st->photo;
    RoutePhotoCommand out = {0};
    const RouteStep *step = route_plan_current(st);
    const RoutePhotoObservation *obs = photo_take_observation(st, in->now_ms);
    if (p->phase >= PHOTO_PARKED) goto done;
    if (!step || step->action > ROUTE_STOP) {
        photo_phase(p, PHOTO_FAULT, PHOTO_REASON_ROUTE_INVALID, in);
        goto done;
    }
    out.mean_mm_s = lower_speed(in->cruise_mm_s, in->observe_limit_mm_s);
    if (step->cruise_rps > 0) out.mean_mm_s = lower_speed(out.mean_mm_s, (int)(500.f*step->cruise_rps*(vm_roll(0)+vm_roll(1))*vm_ground_scale(.001f*MYGO_FAN_PERMILLE)));
    out.yaw_ref_mdeg_s = in->line_yaw_ref_mdeg_s;

    if (p->phase == PHOTO_STRAIGHT && step->action == ROUTE_STOP)
        photo_phase(p, PHOTO_TERMINAL, PHOTO_REASON_NONE, in);
    if (p->phase == PHOTO_STRAIGHT || p->phase == PHOTO_APPROACH)
        photo_corner_observation(st, step, in, obs);
    if (p->phase == PHOTO_APPROACH)
        photo_approach(st, step, in, &out);
    if (p->phase == PHOTO_PIVOT)
        photo_pivot(st, in, obs, &out);
    else if (p->phase == PHOTO_RECOVERY)
        photo_recovery(st, in, obs, &out);
    if (p->phase == PHOTO_TERMINAL)
        photo_terminal(st, route_plan_current(st), in, &out);
    if (p->phase == PHOTO_STRAIGHT && p->next_brake) {
        if (in->now_ms - p->next_brake_ms <= PHOTO_NEXT_BRAKE_MS)
            out.mean_mm_s = lower_speed(out.mean_mm_s, (int)(1000.f*vm_turn_speed()));
        else
            p->next_brake = 0;
    }

done:
    out.phase = p->phase;
    out.reason = p->reason;
    out.exit_heading_mdeg = p->exit_heading_mdeg;
    out.exit_confirmations = p->exit_confirmations;
    if (p->phase >= PHOTO_PARKED) {
        out.mean_mm_s = 0;
        out.yaw_ref_mdeg_s = 0;
    }
    return out;
}
