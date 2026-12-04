/**
 * @file route_plan.c
 * @brief 通用表驱动路线执行引擎实现。
 */
#include "route_plan.h"
#include "../common/control_math.h"
#include "../common/vehicle_model.h"
#include "speed_profile.h"

/* ==================== 默认外圈 4 弯路线表 ==================== */
/* 外圈无场地里程先验 (dist_mm = 0)，依次执行 4 次左直角拐弯并在第 5 步停车。 */
const RouteStep MYGO_OUTER_LAP_PLAN[5] = {
    { ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, 0, 0, 0,  90000, 0, 0 },
    { ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, 0, 0, 0, 180000, 0, 0 },
    { ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, 0, 0, 0, 270000, 0, 0 },
    { ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, 0, 0, 0,      0, 0, 0 },
    { ROUTE_STOP, 0,                     SEG_NONE, 0, 0, 0,      0, 0, 0 }
};

/* 24 路标照片路线表：22 次转向、1 次显式直穿和 1 次终点停车。 */
const RouteStep MYGO_NUMBERED_PHOTO_PLAN[MYGO_NUMBERED_PHOTO_STEP_COUNT] = {
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0,  90000, 0, 0 },
    /* 左上弯后直穿第一个左侧三岔，保持向南航向。 */
    { ROUTE_STRAIGHT, PORT_DOWN | PORT_UP | PORT_LEFT, SEG_NONE, 0, 0, 0, 90000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 180000, 0, PORT_UP },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 270000, 0, 0 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 0, 0, 0, 180000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 270000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0,      0, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0,  90000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 180000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 270000, 0, PORT_UP },
    /* 第 10 弯从北侧垂直汇入第 4->5 弯已驶直道，属于合法重入的 T 字右转路口。 */
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_ALLOW_REENTRY, 0, 0, 0, 180000, 0, 0 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 0, 0, 0,  90000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 180000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 270000, 0, 0 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 0, 0, 0, 180000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 270000, 0, 0 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 0, 0, 0, 180000, 0, 0 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 0, 0, 0,  90000, 0, 0 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 0, 0, 0,      0, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0,  90000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 180000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 270000, 0, PORT_UP },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0,      0, 0, PORT_UP },
    /* 实测末弯弯心 (4189, 0) 至终点中心 (1633, 0) 直距 2556 mm；
     * 照片控制器自观测弯心沿出弯方向投影计量末段停车距离。 */
    { ROUTE_STOP,  0,                      SEG_NONE, 2556, 0, 0,   0, 0, 0 }
};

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
    st->prior = (RoutePriorProfile){0};
    st->learned = (RoutePriorProfile){0};
    st->photo.origin_heading_mdeg = wrap_heading_error_mdeg(start_heading_mdeg, 0);
    st->photo.reference_heading_mdeg = st->photo.origin_heading_mdeg;
    st->photo.prior_anchored = (steps && count > 0 && steps[0].action != ROUTE_STOP &&
                                route_plan_effective_dist_mm(st, 0) > 0);
    st->photo.reloc_count = 0;
    st->photo.terminal_origin_odo = start_odo;
    st->photo.terminal_ready = 1; /* 独立 ROUTE_STOP 测试步骤直接以起点作为停距计量基准 */
}

void route_plan_load_prior(RoutePlanState *st, const RoutePriorProfile *prior)
{
    if (!st) return;
    st->prior = prior ? *prior : (RoutePriorProfile){0};
    if (st->photo.phase == PHOTO_STRAIGHT) {
        const RouteStep *cur = route_plan_current(st);
        st->photo.prior_anchored = (cur && cur->action != ROUTE_STOP &&
                                    route_plan_effective_dist_mm(st, st->step_idx) > 0);
    }
}

int route_plan_effective_dist_mm(const RoutePlanState *st, int step_idx)
{
    if (!st || !st->steps || step_idx < 0 || step_idx >= st->count) return 0;
    if (step_idx < MYGO_ROUTE_MAX_STEPS && step_idx < st->prior.count &&
        st->prior.valid[step_idx] && st->prior.dist_mm[step_idx] > 0) {
        return st->prior.dist_mm[step_idx];
    }
    return st->steps[step_idx].dist_mm;
}

int route_plan_remaining_to_next_brake_mm(const RoutePlanState *st, int odo, int *out_endpoint_is_stop)
{
    if (out_endpoint_is_stop) *out_endpoint_is_stop = 0;
    const RouteStep *cur = route_plan_current(st);
    if (!cur) return -1;
    if (cur->action == ROUTE_STOP) {
        if (out_endpoint_is_stop) *out_endpoint_is_stop = 1;
        int d = route_plan_effective_dist_mm(st, st->step_idx);
        return d > 0 ? d - vehicle_model_odo_delta_mm(odo, st->step_start_odo) : -1;
    }
    int d = route_plan_effective_dist_mm(st, st->step_idx);
    if (d <= 0) return -1;
    int total = d - vehicle_model_odo_delta_mm(odo, st->step_start_odo);
    if (cur->action == ROUTE_LEFT || cur->action == ROUTE_RIGHT) return total;

    /* 连续直穿段不减速，一直累积到下一个左转/右转或终点停车 */
    for (int idx = st->step_idx + 1; idx < st->count; ++idx) {
        const RouteStep *s = &st->steps[idx];
        int sd = route_plan_effective_dist_mm(st, idx);
        if (sd <= 0) return -1;
        total += sd;
        if (s->action == ROUTE_STOP) {
            if (out_endpoint_is_stop) *out_endpoint_is_stop = 1;
            return total;
        }
        if (s->action == ROUTE_LEFT || s->action == ROUTE_RIGHT) return total;
    }
    return -1;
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
    int dist_mm = route_plan_effective_dist_mm(st, st->step_idx);
    /* 当无场地先验距离 (dist_mm <= 0) 时，允许在任意里程由视觉+臂延伸判定触发 */
    if (dist_mm <= 0) return 1;

    int travel = odo - st->step_start_odo;
    enum { PHOTO_DEFAULT_PRIOR_WINDOW_MM = 250 };
    int default_window = cur->window_before_mm == 0 && cur->window_after_mm == 0;
    int lo = mygo_mm_to_counts(dist_mm - (default_window ? PHOTO_DEFAULT_PRIOR_WINDOW_MM : cur->window_before_mm));
    int hi = mygo_mm_to_counts(dist_mm + (default_window ? PHOTO_DEFAULT_PRIOR_WINDOW_MM : cur->window_after_mm));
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
    PHOTO_TURN_SPEED_MARGIN_MM_S = 120,
    PHOTO_APPROACH_LIMIT_MS = 1500,
    PHOTO_APPROACH_LIMIT_MM = 580,
    PHOTO_TURN_LIMIT_MS = 1200,
    PHOTO_TURN_LIMIT_MM = 310,
    PHOTO_TURN_YAW_LIMIT_MDEG_S = 470000,
    PHOTO_TURN_RAMP_MS = 60,
    PHOTO_TURN_RAMP_START_MDEG_S = 180000,
    PHOTO_TURN_DAMP_ANGLE_MDEG = 45000,
    PHOTO_TURN_END_PREDICTION_MS = 95,
    PHOTO_TURN_TAPER_ANGLE_MDEG = 25000,
    PHOTO_PREDICTION_MS = 50,
    PHOTO_RELOC_MAX_DRIFT_MM = 90,
    PHOTO_SETTLE_ANGLE_MDEG = 7500,
    PHOTO_SETTLE_RATE_MDEG_S = 45000,
    PHOTO_OVERTURN_MDEG = 27000,
    PHOTO_RECOVERY_LIMIT_MS = 700,
    PHOTO_RECOVERY_LIMIT_MM = 260,
    PHOTO_RECOVERY_SPEED_MM_S = 450,
    PHOTO_FAR_SPEED_MM_S = 700,
    PHOTO_EXIT_AGE_TRAVEL_MM = 100,
    PHOTO_EXIT_ANGLE_MDEG = 16000,
    PHOTO_EXIT_AGREE_MDEG = 8000,
    PHOTO_EXIT_PAIR_MS = 180,
    PHOTO_NEXT_BRAKE_MS = 150,
    PHOTO_DRS_MIN_ROOM_MM = 650,
    PHOTO_PRIOR_BRAKE_LAG_MS = MYGO_ENABLE_SURVEY_SPRINT ? 20 : 60,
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
    p->last_uncertainty_ms = obs->uncertainty_ms;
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

int route_plan_photo_junction_matches(const RouteStep *step, const RoutePhotoObservation *obs)
{
    return photo_junction_match(step, obs) == PHOTO_JUNCTION_MATCH;
}

static int photo_candidate_position(const RoutePlanState *st, const RoutePhotoObservation *obs,
                                    enum PhotoJunctionMatch match, int *center_odo)
{
    const RoutePhotoState *p = &st->photo;
    if (!photo_junction_observable(obs) ||
        magnitude_i(wrap_heading_error_mdeg(obs->capture_heading_mdeg,
                                           p->reference_heading_mdeg)) > PHOTO_CAPTURE_HEADING_MDEG) return 0;

    *center_odo = obs->capture_odo + mygo_mm_to_counts(obs->junction_range_mm);
    if (!route_plan_in_window(st, *center_odo)) return 0;
    if (p->passed_straight) {
        int separation = vehicle_model_odo_delta_mm(*center_odo, p->passed_straight_odo);
        int site_error = p->passed_straight_error_mm + obs->junction_error_mm + PHOTO_STRAIGHT_SITE_MARGIN_MM;
        /* 位置仍可能重叠时按旧岔口处理。近邻弯初次确认还需强观测证明此处前向无路。
         * 矛盾或不完整的观测仍交由同一候选的复核逻辑处理。 */
        if (separation <= site_error ||
            (match == PHOTO_JUNCTION_MATCH && separation <= PHOTO_STRAIGHT_NEAR_MM &&
             (!obs->junction_strong || !(obs->junction.clear_ports & PORT_UP) ||
              (obs->junction.ports & PORT_UP)))) return 0;
    }
    return 1;
}

static int photo_same_site(const RoutePhotoState *p, const RoutePhotoObservation *obs, int center_odo)
{
    if (!p->straight_locked && !p->corner_frames) return 0;
    int combined_error = p->corner_error_mm + obs->junction_error_mm;
    int tolerance = p->straight_locked ? combined_error + PHOTO_STRAIGHT_SITE_MARGIN_MM
                                       : PHOTO_CORNER_AGREE_MM + combined_error / 2;
    return magnitude_i(vehicle_model_odo_delta_mm(center_odo, p->corner_odo)) <= tolerance;
}

/* 多分支路口防重复进入己方直穿/已驶过支路（同时拦截 ports=15 十字与 PORT_UP 截断的 ports=11/7 三岔） */
static int repeats_exit(const RoutePhotoState *p, const RouteStep *step, const RoutePhotoObservation *obs)
{
    if (!step || (step->seg_flags & SEG_ALLOW_REENTRY) ||
        (step->action != ROUTE_LEFT && step->action != ROUTE_RIGHT)) return 0;
    const int turn_ports = PORT_DOWN | (step->action == ROUTE_LEFT ? PORT_LEFT : PORT_RIGHT);
    const int extra_ports = obs->junction.ports & ~turn_ports;
    if (!extra_ports || (step->expected_ports & extra_ports) == extra_ports) return 0;
    const float heading = (p->origin_heading_mdeg + step->target_heading_mdeg) * .00001745329252f;
    const float c = cosf(heading), s = sinf(heading);
    for (unsigned i = 0; i < p->leg_count; ++i) {
        const float dx = p->driven_legs[i].x1 - p->driven_legs[i].x0;
        const float dy = p->driven_legs[i].y1 - p->driven_legs[i].y0;
        const float length = dx * c + dy * s;
        if (length < 180.f || fabsf(dy * c - dx * s) > length * .25f) continue;
        const float x = obs->junction_x_mm - p->driven_legs[i].x0;
        const float y = obs->junction_y_mm - p->driven_legs[i].y0;
        const float along = x * c + y * s;
        const float side = y * c - x * s - (dy * c - dx * s) * along / length;
        if (along >= -50.f && along < length - 120.f && fabsf(side) <= 95.f) return 1;
    }
    return 0;
}

static void remember_leg(RoutePhotoState *p)
{
    if (p->have_leg_start && p->leg_count < sizeof(p->driven_legs) / sizeof(p->driven_legs[0])) {
        const unsigned i = p->leg_count++;
        p->driven_legs[i].x0 = p->leg_start_x;
        p->driven_legs[i].y0 = p->leg_start_y;
        p->driven_legs[i].x1 = p->corner_x_mm;
        p->driven_legs[i].y1 = p->corner_y_mm;
    }
    p->have_leg_start = 1;
    p->leg_start_x = p->corner_x_mm;
    p->leg_start_y = p->corner_y_mm;
}

int route_plan_photo_candidate_priority(const RoutePlanState *st, const RoutePhotoObservation *obs)
{
    const RouteStep *step = route_plan_current(st);
    if (!step || step->action >= ROUTE_STOP || !obs || obs->step_idx != st->step_idx ||
        (st->photo.phase != PHOTO_STRAIGHT && st->photo.phase != PHOTO_APPROACH)) return 0;

    int center_odo;
    enum PhotoJunctionMatch match = photo_junction_match(step, obs);
    if (match == PHOTO_JUNCTION_MATCH && repeats_exit(&st->photo, step, obs))
        match = PHOTO_JUNCTION_CONFLICT;
    if (!photo_candidate_position(st, obs, match, &center_odo)) return 0;
    if (photo_same_site(&st->photo, obs, center_odo)) {
        if (st->photo.straight_locked)
            return match == PHOTO_JUNCTION_CONFLICT ? 3 : 2;
        return match == PHOTO_JUNCTION_MATCH ? 3 : 2;
    }
    return !st->photo.straight_locked && match == PHOTO_JUNCTION_MATCH;
}

static void photo_corner_observation(RoutePlanState *st, const RouteStep *step,
                                     const RoutePhotoInput *in, const RoutePhotoObservation *obs)
{
    RoutePhotoState *p = &st->photo;
    int center_odo;
    enum PhotoJunctionMatch match = photo_junction_match(step, obs);
    if (match == PHOTO_JUNCTION_MATCH && repeats_exit(p, step, obs))
        match = PHOTO_JUNCTION_CONFLICT;
    if (!photo_candidate_position(st, obs, match, &center_odo) ||
        vehicle_model_odo_delta_mm(in->odo, obs->capture_odo) < -6) return;

    int same_corner = photo_same_site(p, obs, center_odo);
    if (p->straight_locked) {
        if (match == PHOTO_JUNCTION_CONFLICT && same_corner)
            photo_phase(p, PHOTO_FAULT, PHOTO_REASON_STRAIGHT_CONFLICT, in);
        return;
    }
    if (match != PHOTO_JUNCTION_MATCH) {
        if (same_corner) {
            /* 贴近车头或单帧缺口导致证据暂不全 (UNCERTAIN) 时，在配对/历史窗内保留同址候选；明确拓扑冲突除外 */
            if (match == PHOTO_JUNCTION_UNCERTAIN &&
                ((p->corner_frames >= 2 && p->corner_strong &&
                  in->now_ms - p->corner_capture_ms <= PHOTO_CORNER_HISTORY_MS) ||
                 (p->corner_frames == 1 &&
                  obs->captured_ms - p->corner_capture_ms <= PHOTO_CORNER_PAIR_MS))) return;
            /* 同一地面路口的拓扑变化使先前确认失效。证据不足时保留弯心供制动。 */
            p->corner_obscured = 1;
            p->alt_corner_frames = 0;
            /* Keep the braking site while two new matching exposures renew turn authority. */
        }
        return;
    }
    if (p->corner_obscured) {
        p->corner_frames = 0;
        p->corner_strong = 0;
        p->corner_obscured = 0;
    }
    if (p->phase == PHOTO_STRAIGHT) {
        p->alt_corner_frames = 0;
        photo_phase(p, PHOTO_APPROACH, PHOTO_REASON_CANDIDATE, in);
    } else if (p->corner_frames &&
               (!same_corner ||
                vehicle_model_odo_delta_mm(obs->capture_odo, p->corner_capture_odo) < -6 ||
                obs->captured_ms - p->corner_capture_ms > PHOTO_CORNER_PAIR_MS)) {
        /* 已双帧强确认的弯口估测在过期前予以锁定；相互矛盾的弱观测或偏移几何不能篡改已锁定的转向窗口 */
        if (p->corner_frames >= 2 && p->corner_strong) return;
        /* 若主候选仅 1 帧仍在跟踪远处弯口，而新候选突然大幅跳近 (>120 mm) 且直落近端危险区，
         * 先写入备用槽要求连续两帧自洽确认，避免近处单帧伪目标抢占并瞬时触发故障 6 */
        int jump_closer_mm = vehicle_model_odo_delta_mm(p->corner_odo, center_odo);
        int near_range_min = vehicle_model_odo_delta_mm(center_odo, in->odo) - obs->junction_error_mm;
        if (jump_closer_mm > 120 && near_range_min < (int)lroundf(1000.f * car_model.radius)) {
            int alt_agree = p->alt_corner_frames &&
                            obs->captured_ms - p->alt_corner_ms <= PHOTO_CORNER_PAIR_MS &&
                            magnitude_i(vehicle_model_odo_delta_mm(center_odo, p->alt_corner_odo)) <=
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
    p->corner_x_mm = obs->junction_x_mm;
    p->corner_y_mm = obs->junction_y_mm;
    p->corner_odo = center_odo;
    p->corner_capture_odo = obs->capture_odo;
    p->corner_capture_ms = obs->captured_ms;
    p->corner_uncertainty_ms = obs->uncertainty_ms;
    p->corner_error_mm = obs->junction_error_mm;
    p->corner_strong |= !!obs->junction_strong;
    if (p->corner_frames < 2) ++p->corner_frames;
    int step_dist_mm = route_plan_effective_dist_mm(st, st->step_idx);
    if (step_dist_mm > 0 && p->corner_frames >= 2 && p->corner_strong) {
        int expected_odo = st->step_start_odo + mygo_mm_to_counts(step_dist_mm);
        int drift_mm = vehicle_model_odo_delta_mm(center_odo, expected_odo);
        if (magnitude_i(drift_mm) <= PHOTO_RELOC_MAX_DRIFT_MM) {
            p->prior_anchored = 1;
            ++p->reloc_count;
        } else {
            p->prior_anchored = 0;
        }
    }
}

static void photo_advance(RoutePlanState *st, const RoutePhotoInput *in, int from_turn)
{
    RoutePhotoState *p = &st->photo;
    if (st->step_idx >= 0 && st->step_idx < MYGO_ROUTE_MAX_STEPS) {
        int seg_mm = vehicle_model_odo_delta_mm(p->corner_odo, st->step_start_odo);
        if (seg_mm >= 120 && seg_mm <= 10000) {
            st->learned.dist_mm[st->step_idx] = seg_mm;
            st->learned.valid[st->step_idx] = 1U;
            if (st->step_idx + 1 > st->learned.count) st->learned.count = st->step_idx + 1;
        }
    }
    st->executing_turn = 0;
    st->step_start_odo = in->odo;
    st->step_start_heading_mdeg = in->heading_mdeg;
    ++st->step_idx;
    p->completed_turns += from_turn;
    p->passed_straight = !from_turn;
    p->passed_straight_odo = p->corner_odo;
    p->passed_straight_error_mm = p->corner_error_mm;
    p->straight_locked = 0;
    p->corner_frames = 0;
    p->corner_strong = 0;
    p->corner_obscured = 0;
    p->alt_corner_frames = 0;
    p->reference_heading_mdeg = p->exit_heading_mdeg;
    const enum RoutePhotoReason reason = from_turn ? PHOTO_REASON_EXIT_CONFIRMED : PHOTO_REASON_STRAIGHT_PASSED;
    /* Convert centre-to-centre lengths to this step's actual odometer origin. */
    if (st->prior.from_corner_centres && st->step_idx < st->prior.count &&
        st->step_idx < MYGO_ROUTE_MAX_STEPS && st->prior.valid[st->step_idx]) {
        if (from_turn && in->exit_progress_valid)
            st->prior.dist_mm[st->step_idx] -= in->exit_progress_mm;
        else if (!from_turn)
            st->prior.dist_mm[st->step_idx] += vehicle_model_odo_delta_mm(p->corner_odo, in->odo);
        else
            st->prior.valid[st->step_idx] = 0;
    }
    const RouteStep *next = route_plan_current(st);
    p->prior_anchored = (next && next->action != ROUTE_STOP &&
                         route_plan_effective_dist_mm(st, st->step_idx) > 0);
    if (!next) {
        photo_phase(p, PHOTO_FAULT, PHOTO_REASON_ROUTE_INVALID, in);
    } else if (next->action == ROUTE_STOP) {
        p->terminal_ready = !from_turn || (in->exit_progress_valid &&
                             in->exit_progress_mm >= -(int)lroundf(1000.f * car_model.radius) &&
                             in->exit_progress_mm <= (int)(1000.f * (1.5708f * car_model.radius +
                                                       vm_turn_speed() * .30f)) + PHOTO_RECOVERY_LIMIT_MM);
        p->terminal_origin_odo = in->odo;
        p->terminal_projection_mm = from_turn ? in->exit_progress_mm : 0;
        photo_phase(p, PHOTO_TERMINAL, reason, in);
    } else {
        photo_phase(p, PHOTO_STRAIGHT, reason, in);
    }
}

static void photo_cross_straight(RoutePlanState *st, const RouteStep *step,
                                 const RoutePhotoInput *in, RoutePhotoCommand *out)
{
    RoutePhotoState *p = &st->photo;
    int travel = vehicle_model_odo_delta_mm(in->odo, p->phase_start_odo);
    int range = vehicle_model_odo_delta_mm(p->corner_odo, in->odo);
    if (travel < -8 || travel > PHOTO_STRAIGHT_LIMIT_MM ||
        in->now_ms - p->phase_start_ms >= PHOTO_STRAIGHT_LIMIT_MS ||
        range < -p->corner_error_mm) {
        photo_phase(p, PHOTO_FAULT, PHOTO_REASON_STRAIGHT_LIMIT, in);
        return;
    }

    /* 路口框线淡出后仍需新鲜的循线观测和有效惯导，才允许继续移动或交接。 */
    if (!in->line_valid || !in->yaw_valid || in->speed_mm_s < -50 ||
        magnitude_i(wrap_heading_error_mdeg(in->heading_mdeg, p->reference_heading_mdeg)) >
            PHOTO_EXIT_ANGLE_MDEG) {
        out->mean_mm_s = 0;
        out->yaw_ref_mdeg_s = 0;
        return;
    }
    /* Topology and heading establish a through-crossing. Speed is planned separately. */
    if (range <= PHOTO_STRAIGHT_HANDOFF_MM) {
        p->exit_heading_mdeg = wrap_heading_error_mdeg(p->origin_heading_mdeg + step->target_heading_mdeg, 0);
        photo_advance(st, in, 0);
    }
}

static int photo_turn_brake_speed(const RoutePhotoInput *in, int range_min_mm,
                                  unsigned uncertainty_ms, float fan)
{
    const float room = .001f * range_min_mm - car_model.radius;
    const float speed = .001f * bound(in->speed_mm_s, 0, SPEED_PROFILE_MAX_MM_S);
    const float end = .001f * lroundf(1000.f * vm_turn_speed_at(fan));
    return (int)lroundf(1000.f * vm_brake_envelope_at(room, speed, end,
                                                     .001f * uncertainty_ms, fan));
}

static void photo_approach(RoutePlanState *st, const RouteStep *step,
                           const RoutePhotoInput *in, RoutePhotoCommand *out)
{
    RoutePhotoState *p = &st->photo;
    int range_mm = vehicle_model_odo_delta_mm(p->corner_odo, in->odo);
    int range_min = range_mm - p->corner_error_mm;
    int range_max = range_mm + p->corner_error_mm;
    int confirmed = !p->corner_obscured && p->corner_frames >= 2 && p->corner_strong;
    int fresh = photo_recent(in->now_ms, p->corner_capture_ms, p->corner_uncertainty_ms);
    int perception_alive = p->have_frame &&
        photo_recent(in->now_ms, p->last_capture_ms, p->last_uncertainty_ms) &&
        in->line_valid;
    int ready_evidence = in->line_valid && (fresh || (confirmed && perception_alive));
    if (p->straight_locked) {
        photo_cross_straight(st, step, in, out);
        return;
    }
    const int lead_mm = (int)lroundf(1000.f * car_model.radius);
    int local_travel = vehicle_model_odo_delta_mm(in->odo, p->phase_start_odo);
    if (local_travel < -8 || local_travel > PHOTO_APPROACH_LIMIT_MM ||
        in->now_ms - p->phase_start_ms >= PHOTO_APPROACH_LIMIT_MS ||
        in->now_ms - p->corner_capture_ms > PHOTO_CORNER_HISTORY_MS || range_max < 0) {
        if (confirmed && range_min <= lead_mm) {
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

    if (step->action == ROUTE_STRAIGHT && confirmed &&
        (MYGO_ENABLE_SURVEY_SPRINT ? ready_evidence : fresh) &&
        range_max <= PHOTO_STRAIGHT_LOCK_RANGE_MM) {
        p->straight_locked = 1;
        p->phase_start_ms = in->now_ms;
        p->phase_start_odo = in->odo;
        photo_cross_straight(st, step, in, out);
        return;
    }

    const float fan = in->fan_permille > 0 ? 0.001f * (float)in->fan_permille : 0.001f * MYGO_FAN_PERMILLE;
    int speed = bound(in->speed_mm_s, 0, SPEED_PROFILE_MAX_MM_S);
    if (step->action == ROUTE_STRAIGHT) return;
    int turn_speed = (int)lroundf(1000.f * vm_turn_speed_at(fan));
    const int approach = photo_turn_brake_speed(in, range_min, p->corner_uncertainty_ms, fan);
    out->mean_mm_s = lower_speed(out->mean_mm_s, approach);
    if ((!ready_evidence || p->corner_obscured) && range_min <= lead_mm) {
        /* 接近入弯窗口但尚未收到新鲜证据或感知未存活时，先停住车速等待有效帧到来 */
        out->mean_mm_s = 0;
        out->yaw_ref_mdeg_s = 0;
    }
    if (!confirmed || step->action == ROUTE_STRAIGHT) return;

    /* 即使旧帧在两次释放间短暂过期，连续延迟帧仍可相互印证确认位置；起转需满足未失线，且弯口新鲜或已确认且感知存活 */
    if (range_min < PHOTO_TURN_LATE_MM || (range_min <= lead_mm && !ready_evidence)) {
        p->reason = PHOTO_REASON_BRAKING_WINDOW;
        if (range_min < PHOTO_TURN_LATE_MM) {
            photo_phase(p, PHOTO_FAULT, PHOTO_REASON_BRAKING_WINDOW, in);
        } else {
            out->mean_mm_s = 0;
            out->yaw_ref_mdeg_s = 0;
        }
        return;
    }
    if (!ready_evidence || range_mm > (int)lroundf(1000.f * car_model.radius + speed * car_model.lag) ||
        !in->yaw_valid || in->speed_mm_s < -50 ||
        in->speed_mm_s > turn_speed + PHOTO_TURN_SPEED_MARGIN_MM_S ||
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

static int photo_heading_request(int error_mdeg, int yaw_mdeg_s)
{
    return bound(5 * (error_mdeg - yaw_mdeg_s * PHOTO_PREDICTION_MS / 1000),
                 -125000, 125000);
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
    const float fan = in->fan_permille > 0 ? 0.001f * (float)in->fan_permille : 0.001f * MYGO_FAN_PERMILLE;
    const float turn_mps = vm_turn_speed_at(fan);
    int travel_mm = vehicle_model_odo_delta_mm(in->odo, p->phase_start_odo);
    const int turn_travel_limit_mm = (int)(1000.f * (1.5708f * car_model.radius + turn_mps * .30f));
    if (in->now_ms - p->phase_start_ms >= PHOTO_TURN_LIMIT_MS || travel_mm < -8 ||
        travel_mm > turn_travel_limit_mm || remaining < -PHOTO_OVERTURN_MDEG ||
        turned < -PHOTO_OVERTURN_MDEG) {
        photo_phase(p, PHOTO_FAULT, PHOTO_REASON_TURN_LIMIT, in);
        return;
    }
    const float speed = fminf(.001f * in->cruise_mm_s, turn_mps);
    out->mean_mm_s = (int)lroundf(1000.f * speed);
    out->yaw_ref_mdeg_s = 0;
    if (!in->yaw_valid) {
        out->mean_mm_s = 0;
        return;
    }

    const float rad_per_mdeg = .00001745329252f;
    const float predicted_rad = (remaining - p->direction * in->yaw_mdeg_s * car_model.lag) * rad_per_mdeg;
    const int predicted = (int)lroundf(predicted_rad / rad_per_mdeg);
    const float arc = speed / car_model.radius;
    const float close = sqrtf(2.f * car_model.yaw_decel * fabsf(predicted_rad));
    /* 末段线性收敛带抑制最末数度的航向过冲 */
    const float settle_gain = MYGO_ENABLE_SURVEY_SPRINT ? 36.f : 15.f;
    const float rate = fminf(arc, fminf(close, settle_gain * fabsf(predicted_rad)));
    out->yaw_ref_mdeg_s = (int)lroundf(p->direction * copysignf(rate, predicted_rad) / rad_per_mdeg);
    /* 弯道末段提前捕获的远端出弯线可用于预热恢复历史；正式推进路线步仍要求进入 RECOVERY 后再获一次带近端实测的捕获 */
    if (obs && turned >= 60000 && magnitude_i(error) <= PHOTO_EXIT_ANGLE_MDEG &&
        magnitude_i(in->yaw_mdeg_s) <= 2 * PHOTO_SETTLE_RATE_MDEG_S)
        photo_exit_observation(p, in, obs, 0);
    if (MYGO_ENABLE_SURVEY_SPRINT && in->exit_progress_valid &&
        st->prior.from_corner_centres && magnitude_i(error) <= PHOTO_SETTLE_ANGLE_MDEG &&
        magnitude_i(predicted) <= PHOTO_SETTLE_ANGLE_MDEG &&
        st->step_idx + 1 < st->prior.count && st->prior.valid[st->step_idx + 1]) {
        const RouteStep *next = &st->steps[st->step_idx + 1];
        const float current = .001f * fmaxf(in->speed_mm_s, 0.f);
        const float yaw = fmaxf(rate, rad_per_mdeg * fabsf(in->yaw_mdeg_s));
        const float friction_speed = yaw > 0.f ? vm_lateral_limit_at(fan) / yaw : .001f * in->cruise_mm_s;
        const int stop = next->action == ROUTE_STOP;
        const int lead = stop ? PHOTO_STOP_TOL_MM / 2 : (int)lroundf(1000.f * car_model.radius);
        const int range_mm = st->prior.dist_mm[st->step_idx + 1] - in->exit_progress_mm -
                             PHOTO_RELOC_MAX_DRIFT_MM - lead - PHOTO_CONFIRM_BAND_MM;
        const float next_speed = vm_brake_envelope_at(.001f * range_mm, current,
            stop ? 0.f : turn_mps, .001f * PHOTO_PRIOR_BRAKE_LAG_MS, fan);
        const int cap = (int)lroundf(1000.f * fminf(friction_speed, next_speed));
        const int wanted = lower_speed(in->cruise_mm_s, cap);
        if (wanted > out->mean_mm_s) out->mean_mm_s = wanted;
    }
    if (turned >= 60000 && magnitude_i(error) <= PHOTO_SETTLE_ANGLE_MDEG &&
        magnitude_i(predicted) <= PHOTO_SETTLE_ANGLE_MDEG &&
        magnitude_i(in->yaw_mdeg_s) <= PHOTO_SETTLE_RATE_MDEG_S) {
        st->executing_turn = 0;
        photo_phase(p, PHOTO_RECOVERY, PHOTO_REASON_TURN_SETTLED, in);
        out->mean_mm_s = lower_speed(out->mean_mm_s, (int)(1000.f * turn_mps));
    }
}

static int photo_exit_fresh(const RoutePhotoInput *in, uint32_t captured_ms,
                            uint32_t uncertainty_ms, int odo)
{
    int travel_mm = vehicle_model_odo_delta_mm(in->odo, odo);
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
    int separation = vehicle_model_odo_delta_mm(obs->capture_odo, p->exit_capture_odo);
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

#if MYGO_ENABLE_SURVEY_SPRINT
static int photo_preview_brake_speed(const RoutePhotoState *p, const RoutePhotoInput *in, float fan)
{
    const RoutePhotoObservation *node = &p->preview[0];
    const int range_min = node->junction_range_mm - node->junction_error_mm -
        vehicle_model_odo_delta_mm(in->odo, node->capture_odo);
    return photo_turn_brake_speed(in, range_min, node->uncertainty_ms, fan);
}
#endif

static void photo_recovery(RoutePlanState *st, const RoutePhotoInput *in,
                           const RoutePhotoObservation *obs, RoutePhotoCommand *out)
{
    RoutePhotoState *p = &st->photo;
    int error = wrap_heading_error_mdeg(p->exit_heading_mdeg, in->heading_mdeg);
    int travel_mm = vehicle_model_odo_delta_mm(in->odo, p->phase_start_odo);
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

    const RouteStep *next = st->step_idx + 1 < st->count ? &st->steps[st->step_idx + 1] : NULL;
    if (steady && obs && next && !photo_after(p->phase_start_ms, obs->captured_ms) &&
        magnitude_i(wrap_heading_error_mdeg(obs->capture_heading_mdeg, p->exit_heading_mdeg)) <= PHOTO_EXIT_ANGLE_MDEG &&
        photo_junction_match(next, obs) == PHOTO_JUNCTION_MATCH) {
        RoutePhotoObservation last = p->preview[0];
        const int shift = vehicle_model_odo_delta_mm(obs->capture_odo, last.capture_odo);
        const int same = p->preview_count && obs->captured_ms - last.captured_ms <= PHOTO_CORNER_PAIR_MS &&
            magnitude_i(shift + obs->junction_range_mm - last.junction_range_mm) <= PHOTO_CORNER_AGREE_MM;
        p->preview_count = same ? 2u : 1u;
        if (same) p->preview[1] = last;
        p->preview[0] = *obs;
        p->next_brake = 1;
        p->next_brake_ms = in->now_ms;
    }
    const int paired_node = p->preview_count == 2 &&
        photo_recent(in->now_ms, p->preview[0].captured_ms, p->preview[0].uncertainty_ms) &&
        p->preview[0].junction_strong && p->preview[1].junction_strong;
    const float fan = in->fan_permille > 0 ? 0.001f * (float)in->fan_permille : 0.001f * MYGO_FAN_PERMILLE;
    const int turn_mm_s = (int)(1000.f * vm_turn_speed_at(fan));
    const int recovering = steady && p->exit_confirmations;
    int speed = recovering ? in->cruise_mm_s : turn_mm_s;
    out->yaw_ref_mdeg_s = in->yaw_valid ? photo_heading_request(error, in->yaw_mdeg_s) : 0;
#if MYGO_ENABLE_SURVEY_SPRINT
    if (in->yaw_valid && p->exit_confirmations) {
        const float alignment = vm_bound(1.f - fabsf(error) / PHOTO_EXIT_ANGLE_MDEG, 0.f, 1.f);
        const int correction = bound(p->exit_yaw_ref_mdeg_s, -90000, 90000);
        out->yaw_ref_mdeg_s += (int)lroundf(alignment * correction);
        if (!recovering) {
            const float settling = vm_bound(1.f - fabsf(in->yaw_mdeg_s) /
                                              (3.f * PHOTO_SETTLE_RATE_MDEG_S), 0.f, 1.f);
            speed += (int)lroundf(alignment * settling * fmaxf(0.f, in->cruise_mm_s - speed));
        }
    }
    if (p->next_brake && in->now_ms - p->next_brake_ms <= PHOTO_NEXT_BRAKE_MS && next &&
        (next->action == ROUTE_LEFT || next->action == ROUTE_RIGHT))
        speed = lower_speed(speed, photo_preview_brake_speed(p, in, fan));
#else
    if (p->next_brake && in->now_ms - p->next_brake_ms <= PHOTO_NEXT_BRAKE_MS)
        speed = lower_speed(speed, turn_mm_s);
    if (recovering) out->yaw_ref_mdeg_s += bound(p->exit_yaw_ref_mdeg_s, -90000, 90000);
#endif
    out->mean_mm_s = in->yaw_valid ? lower_speed(out->mean_mm_s, speed) : 0;
    /* 连续三帧远端条纹一致，或出弯预览锁定下一节点，可在近端遮挡时安全交接 */
    if (steady && ((p->exit_confirmations >= 2 && (p->exit_near || p->exit_confirmations == 3)) ||
                   (p->exit_capture_ms && in->now_ms - p->exit_capture_ms <= PHOTO_EXIT_PAIR_MS &&
                    paired_node && in->line_valid))) {
        photo_advance(st, in, 1);
        if (paired_node && p->phase == PHOTO_STRAIGHT) {
            photo_corner_observation(st, next, in, &p->preview[1]);
            photo_corner_observation(st, next, in, &p->preview[0]);
        }
    }
}

static void photo_terminal(RoutePlanState *st, const RouteStep *step,
                           const RoutePhotoInput *in, RoutePhotoCommand *out)
{
    (void)step;
    RoutePhotoState *p = &st->photo;
    const float fan = in->fan_permille > 0 ? 0.001f * (float)in->fan_permille : 0.001f * MYGO_FAN_PERMILLE;
    int dist_mm = route_plan_effective_dist_mm(st, st->step_idx);
    if (dist_mm <= 0 || !p->terminal_ready) {
        photo_phase(p, PHOTO_FAULT, PHOTO_REASON_NO_STOP_DISTANCE, in);
        return;
    }
    int progress = p->terminal_projection_mm + vehicle_model_odo_delta_mm(in->odo, p->terminal_origin_odo);
    int remaining = dist_mm - progress;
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
    int approach = (int)(1000.f * vm_brake_envelope_at(.001f * (remaining - PHOTO_STOP_TOL_MM / 2),
                                                     .001f * in->speed_mm_s, 0.f, 0.f, fan));
    out->mean_mm_s = lower_speed(out->mean_mm_s, approach);
    if (!out->mean_mm_s) out->yaw_ref_mdeg_s = 0;
}

RoutePhotoCommand route_plan_tick_photo(RoutePlanState *st, const RoutePhotoInput *in)
{
    RoutePhotoState *p = &st->photo;
    RoutePhotoCommand out = {0};
    const RouteStep *step = route_plan_current(st);
    const RoutePhotoObservation *obs = photo_take_observation(st, in->now_ms);
    const float fan = in->fan_permille > 0 ? 0.001f * (float)in->fan_permille : 0.001f * MYGO_FAN_PERMILLE;
    if (p->phase >= PHOTO_PARKED) goto done;
    if (!step || step->action > ROUTE_STOP) {
        photo_phase(p, PHOTO_FAULT, PHOTO_REASON_ROUTE_INVALID, in);
        goto done;
    }
    out.mean_mm_s = lower_speed(in->cruise_mm_s, in->observe_limit_mm_s);
    if (step->cruise_rps > 0)
        out.mean_mm_s = lower_speed(out.mean_mm_s,
            (int)(500.f * step->cruise_rps * (vm_roll(0) + vm_roll(1)) * vm_ground_scale(fan)));
    out.yaw_ref_mdeg_s = in->line_yaw_ref_mdeg_s;

    if (p->phase == PHOTO_STRAIGHT && step->action == ROUTE_STOP)
        photo_phase(p, PHOTO_TERMINAL, PHOTO_REASON_NONE, in);
    if (p->phase == PHOTO_STRAIGHT || p->phase == PHOTO_APPROACH)
        photo_corner_observation(st, step, in, obs);
    if (p->phase == PHOTO_STRAIGHT && (step->action == ROUTE_LEFT || step->action == ROUTE_RIGHT)) {
        const RoutePhotoObservation *preview = &p->observation;
        int center_odo;
        /* A junction can bound braking distance before all its branches are visible. */
        if (p->have_frame && preview->frame_seq == p->last_frame_seq && preview->step_idx == st->step_idx &&
            photo_recent(in->now_ms, preview->captured_ms, preview->uncertainty_ms) &&
            (preview->junction.ports & PORT_DOWN) && !(preview->junction.ports & PORT_UP) &&
            photo_candidate_position(st, preview, PHOTO_JUNCTION_UNCERTAIN, &center_odo)) {
            const int range_mm = vehicle_model_odo_delta_mm(center_odo, in->odo);
            const int cap = photo_turn_brake_speed(in, range_mm - preview->junction_error_mm,
                                                   preview->uncertainty_ms, fan);
            out.mean_mm_s = lower_speed(out.mean_mm_s, cap);
        }
    }
    int is_stop = 0;
    int rem_mm = route_plan_remaining_to_next_brake_mm(st, in->odo, &is_stop);
    out.remaining_turn_mm = rem_mm;
    /* Query at the origin: a negative remainder can mean overrun, not missing prior. */
    int have_brake_prior = route_plan_remaining_to_next_brake_mm(st, st->step_start_odo, 0) > 0;
    if (have_brake_prior && rem_mm < -PHOTO_RELOC_MAX_DRIFT_MM) p->prior_anchored = 0;
    if ((p->phase == PHOTO_STRAIGHT ||
         (p->phase == PHOTO_APPROACH && step->action == ROUTE_STRAIGHT)) &&
        step->action != ROUTE_STOP && have_brake_prior) {
        int margin_mm = step->window_before_mm > 0 ? step->window_before_mm :
            (MYGO_ENABLE_SURVEY_SPRINT ? PHOTO_RANGE_ERROR_MM : PHOTO_CORNER_MAX_ERROR_MM);
        int lead_mm = is_stop ? (PHOTO_STOP_TOL_MM / 2) : (int)lroundf(1000.f * car_model.radius);
        float end_mps = is_stop ? 0.f : vm_turn_speed_at(fan);
        int prior_limit = (int)lroundf(1000.f * vm_brake_envelope_at(
            0.001f * (float)(rem_mm - margin_mm - lead_mm),
            0.001f * (float)bound(in->speed_mm_s, 0, SPEED_PROFILE_MAX_MM_S),
            end_mps, 0.001f * PHOTO_PRIOR_BRAKE_LAG_MS, fan));
        out.mean_mm_s = lower_speed(out.mean_mm_s, prior_limit);
    }
    out.drs_eligible = (p->phase == PHOTO_STRAIGHT && p->prior_anchored && rem_mm >= PHOTO_DRS_MIN_ROOM_MM);
    if (p->phase == PHOTO_APPROACH)
        photo_approach(st, step, in, &out);
    if (p->phase == PHOTO_PIVOT)
        photo_pivot(st, in, obs, &out);
    else if (p->phase == PHOTO_RECOVERY)
        photo_recovery(st, in, obs, &out);
    if (p->phase == PHOTO_TERMINAL)
        photo_terminal(st, route_plan_current(st), in, &out);
    if (p->phase == PHOTO_STRAIGHT && p->next_brake) {
        if (in->now_ms - p->next_brake_ms > PHOTO_NEXT_BRAKE_MS) {
            p->next_brake = 0;
        } else {
#if MYGO_ENABLE_SURVEY_SPRINT
            const RouteStep *current = route_plan_current(st);
            if (current && (current->action == ROUTE_LEFT || current->action == ROUTE_RIGHT))
                out.mean_mm_s = lower_speed(out.mean_mm_s, photo_preview_brake_speed(p, in, fan));
#else
            out.mean_mm_s = lower_speed(out.mean_mm_s, (int)(1000.f * vm_turn_speed_at(fan)));
#endif
        }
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
