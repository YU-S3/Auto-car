/**
 * @file route_plan.c
 * @brief 通用表驱动路线执行引擎实现。
 */
#include "route_plan.h"
#include "camera_geom.h"
#include "control_math.h"

/* ==================== 默认外圈 4 弯路线表 ==================== */
/* 外圈无场地里程先验 (dist_mm = 0)，依次执行 4 次左直角拐弯并在第 5 步停车。 */
const RouteStep MYGO_OUTER_LAP_PLAN[5] = {
    { ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, 0, 0, 0,  90000, 0 },
    { ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, 0, 0, 0, 180000, 0 },
    { ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, 0, 0, 0, 270000, 0 },
    { ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, 0, 0, 0,      0, 0 },
    { ROUTE_STOP, 0,                     SEG_NONE, 0, 0, 0,      0, 0 }
};

/* 24 路标 22 弯照片路线表（LLLRLLLLLRRLLRLRRRLLLL -> 累计 +8*90° 回正发车航向） */
const RouteStep MYGO_NUMBERED_PHOTO_PLAN[23] = {
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0,  90000, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 180000, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 270000, 0 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 0, 0, 0, 180000, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 270000, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0,      0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0,  90000, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 180000, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 270000, 0 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 0, 0, 0, 180000, 0 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 0, 0, 0,  90000, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 180000, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 270000, 0 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 0, 0, 0, 180000, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 270000, 0 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 0, 0, 0, 180000, 0 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 0, 0, 0,  90000, 0 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 0, 0, 0,      0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0,  90000, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 180000, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 270000, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0,      0, 0 },
    { ROUTE_STOP,  0,                      SEG_NONE, 0, 0, 0,      0, 0 }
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
                  (!required_port || (jv->ports & required_port));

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
