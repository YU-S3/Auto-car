/**
 * @file test_photo_route.c
 * @brief 照片路线规划器单元测试：验证候选路口制动、镜像双帧收角、出弯双帧确认与末段投影停车。
 */
#include "../control/common/vehicle_model.h"
#include "../control/planning/route_plan.h"
#include "../control/planning/speed_profile.h"
#include <assert.h>
#include <stdio.h>

static const RouteStep left_plan[] = {
    {ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, 0, 0, 0, 90000, 0, 0},
    {ROUTE_STOP, 0, SEG_NONE, 400, 0, 0, 90000, 0, 0}
};
static const RouteStep right_plan[] = {
    {ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 0, 0, 0, 270000, 0, 0},
    {ROUTE_STOP, 0, SEG_NONE, 400, 0, 0, 270000, 0, 0}
};

static RoutePhotoInput input(uint32_t now, int distance_mm, int heading, int yaw, int speed)
{
    return (RoutePhotoInput){
        .now_ms = now, .odo = mygo_mm_to_counts(distance_mm),
        .heading_mdeg = heading, .yaw_mdeg_s = yaw, .yaw_valid = 1,
        .speed_mm_s = speed, .cruise_mm_s = 2800, .observe_limit_mm_s = 2000,
        .line_valid = 1
    };
}

static RoutePhotoObservation corner(uint32_t seq, uint32_t captured_ms, int distance_mm,
                                    int heading, int ports, int range_mm, int strong)
{
    return (RoutePhotoObservation){
        .frame_seq = seq, .captured_ms = captured_ms, .uncertainty_ms = 5,
        .capture_odo = mygo_mm_to_counts(distance_mm), .capture_heading_mdeg = heading,
        .junction = {.detected = 1, .ports = ports, .clear_ports = (ports & PORT_UP) ? 0 : PORT_UP}, .junction_range_mm = range_mm,
        .junction_error_mm = 10, .junction_strong = strong
    };
}

static RoutePhotoCommand observe(RoutePlanState *st, RoutePhotoInput in, RoutePhotoObservation obs)
{
    route_plan_submit_photo(st, &obs);
    return route_plan_tick_photo(st, &in);
}

static RoutePhotoCommand tick(RoutePlanState *st, uint32_t now, int distance_mm,
                             int heading, int yaw, int speed)
{
    RoutePhotoInput in = input(now, distance_mm, heading, yaw, speed);
    return route_plan_tick_photo(st, &in);
}

static void begin_turn(RoutePlanState *st, const RouteStep *plan, int heading)
{
    route_plan_init(st, plan, 2, 0, heading);
    RoutePhotoObservation first = corner(4, 10, 0, heading, plan[0].expected_ports, 300, 1);
    RoutePhotoObservation second = corner(5, 90, 70, heading, plan[0].expected_ports, 230, 1);
    RoutePhotoCommand out = observe(st, input(70, 67, heading, 0, 1500), first);
    assert(out.phase == PHOTO_APPROACH && out.mean_mm_s < 2000);
    assert(st->photo.corner_frames == 1);
    out = observe(st, input(72, 68, heading, 0, 1500), first);
    assert(out.phase == PHOTO_APPROACH && st->photo.corner_frames == 1);
    out = tick(st, 145, 157, heading, 0, 600);
    assert(out.phase == PHOTO_APPROACH && st->photo.corner_frames == 1);
    assert(out.mean_mm_s > 0 && out.mean_mm_s < 2000); /* 窗外继续按制动包络减速 */
    out = observe(st, input(150, 157, heading, 0, 600), second);
    assert(out.phase == PHOTO_APPROACH && st->photo.corner_frames == 2);
    out = tick(st, 154, 190, heading, 0, 600);
    assert(out.phase == PHOTO_PIVOT && out.reason == PHOTO_REASON_TURN_ENTER);
    assert(st->photo.corner_frame_seq == 5 && st->step_idx == 0);
    assert(plan[0].action == ROUTE_LEFT ? out.yaw_ref_mdeg_s > 0 : out.yaw_ref_mdeg_s < 0);
}

static void test_braking_and_wrong_corner(void)
{
    RoutePlanState st;
    route_plan_init(&st, left_plan, 2, 0, 0);
    RoutePhotoCommand out = observe(&st, input(201, 130, 0, 0, 600),
                                    corner(1, 10, 100, 0, PORT_DOWN | PORT_LEFT, 130, 1));
    assert(out.phase == PHOTO_STRAIGHT);
    out = observe(&st, input(203, 132, 0, 0, 600),
                  corner(2, 190, 102, 0, PORT_DOWN | PORT_RIGHT, 130, 1));
    assert(out.phase == PHOTO_STRAIGHT && out.mean_mm_s < 2000 && st.photo.corner_frames == 0);
    out = observe(&st, input(205, 134, 0, 0, 1400),
                  corner(3, 191, 110, 0, PORT_DOWN | PORT_LEFT, 120, 0));
    assert(out.phase == PHOTO_APPROACH && out.mean_mm_s < 2000);
    out = observe(&st, input(207, 136, 0, 0, 600),
                  corner(4, 193, 112, 0, PORT_DOWN | PORT_LEFT, 118, 0));
    assert(out.phase == PHOTO_APPROACH && st.photo.corner_frames == 2);
    out = observe(&st, input(209, 138, 0, 0, 1400),
                  corner(5, 195, 114, 0, PORT_DOWN | PORT_LEFT, 116, 1));
    assert(out.phase == PHOTO_APPROACH && out.mean_mm_s < 1400);
    out = tick(&st, 211, 139, 0, 0, 600);
    assert(out.phase == PHOTO_PIVOT && out.reason == PHOTO_REASON_TURN_ENTER);
    assert(out.mean_mm_s > 0 && out.yaw_ref_mdeg_s > 0);
    route_plan_init(&st, left_plan, 2, 0, 0);
    observe(&st, input(20, 0, 0, 0, 950), corner(1, 15, 0, 0, PORT_DOWN | PORT_LEFT, 54, 1));
    out = observe(&st, input(40, 25, 0, 0, 950), corner(2, 36, 20, 0, PORT_DOWN | PORT_LEFT, 34, 1));
    assert(out.phase == PHOTO_FAULT && out.reason == PHOTO_REASON_BRAKING_WINDOW);
    assert(!st.finished && st.step_idx == 0);
}

static void test_turn_budget_and_mirrored_settle(void)
{
    RoutePlanState st;
    begin_turn(&st, right_plan, -160000);
    RoutePhotoCommand out = tick(&st, 310, 286, 110000, -300000, 620);
    assert(out.exit_heading_mdeg == 110000);
    assert(out.phase == PHOTO_PIVOT && out.yaw_ref_mdeg_s > 0);
    out = tick(&st, 320, 290, 110000, -20000, 530);
    assert(out.phase == PHOTO_RECOVERY && st.step_idx == 0);
    out = tick(&st, 1020, 300, 110000, 0, 0);
    assert(out.phase == PHOTO_FAULT && out.reason == PHOTO_REASON_EXIT_LIMIT);

    begin_turn(&st, right_plan, -160000);
    const int budget_end = 190 + (int)(1000.f * (1.5708f * car_model.radius + vm_turn_speed() * .30f));
    out = tick(&st, 316, budget_end, -160000, 0, 600);
    assert(out.phase == PHOTO_PIVOT);
    out = tick(&st, 318, budget_end + 5, -160000, 0, 600);
    assert(out.phase == PHOTO_FAULT && out.reason == PHOTO_REASON_TURN_LIMIT);
}

static void test_exit_and_terminal(void)
{
    RoutePlanState st;
    begin_turn(&st, left_plan, 160000);
    RoutePhotoCommand out = tick(&st, 310, 286, -110000, 300000, 620);
    assert(out.exit_heading_mdeg == -110000);
    assert(out.phase == PHOTO_PIVOT && out.yaw_ref_mdeg_s < 0);
    out = tick(&st, 320, 290, -110000, 24000, 530);
    assert(out.phase == PHOTO_RECOVERY && st.step_idx == 0);

    RoutePhotoObservation first = {
        .frame_seq = 6, .captured_ms = 322, .capture_odo = mygo_mm_to_counts(291),
        .capture_heading_mdeg = -110000, .exit_heading_mdeg = -109000, .exit_far = 1
    };
    RoutePhotoInput in = input(342, 301, -110000, 0, 530);
    first.step_idx = 1;
    out = observe(&st, in, first);
    assert(out.exit_confirmations == 0 && out.mean_mm_s <= (int)(1000.f * vm_turn_speed()));
    first.step_idx = 0;
    out = observe(&st, in, first);
    assert(out.exit_confirmations == 1 && out.mean_mm_s >= 530);
    first.exit_near = 1;
    out = observe(&st, in, first);
    assert(out.exit_confirmations == 1 && st.step_idx == 0);

    RoutePhotoObservation second = first;
    second.frame_seq = 7;
    second.captured_ms = 321;
    out = observe(&st, in, second);
    assert(out.exit_confirmations == 1 && st.step_idx == 0);

    second.captured_ms = 352;
    second.capture_odo = mygo_mm_to_counts(304);
    second.exit_near = 0;
    in = input(372, 315, -110000, 0, 600);
    out = observe(&st, in, second);
    assert(out.exit_confirmations == 2 && out.phase == PHOTO_RECOVERY && st.step_idx == 0);

    second.frame_seq = 8;
    second.captured_ms = 382;
    second.capture_odo = mygo_mm_to_counts(316);
    second.exit_near = 1;
    in = input(402, 329, -110000, 0, 600);
    in.exit_progress_valid = 1;
    in.exit_progress_mm = 85;
    out = observe(&st, in, second);
    assert(out.phase == PHOTO_TERMINAL && st.step_idx == 1 && !st.finished);
    assert(out.mean_mm_s > 0);
    out = tick(&st, 1300, 619, -110000, 0, 420);
    assert(out.phase == PHOTO_TERMINAL && out.mean_mm_s == 0);
    out = tick(&st, 1320, 640, -110000, 0, 60);
    assert(out.phase == PHOTO_PARKED && out.mean_mm_s == 0 && st.finished);
}

static void test_exit_qualification_and_travel_limit(void)
{
    RoutePlanState st;
    begin_turn(&st, left_plan, 160000);
    RoutePhotoCommand out = tick(&st, 320, 290, -110000, 0, 500);
    assert(out.phase == PHOTO_RECOVERY);

    RoutePhotoObservation stripe = {
        .frame_seq = 6, .captured_ms = 311, .capture_odo = mygo_mm_to_counts(288),
        .capture_heading_mdeg = -110000, .exit_heading_mdeg = -110000,
        .exit_far = 1, .exit_near = 1
    };
    out = observe(&st, input(335, 296, -110000, 0, 400), stripe);
    assert(out.exit_confirmations == 0);
    stripe.frame_seq = 7;
    stripe.captured_ms = 340;
    stripe.capture_odo = mygo_mm_to_counts(298);
    out = observe(&st, input(345, 300, -110000, 0, 400), stripe);
    assert(out.exit_confirmations == 1);
    stripe.frame_seq = 8;
    stripe.captured_ms = 350;
    stripe.capture_odo = mygo_mm_to_counts(302);
    stripe.exit_heading_mdeg = -97000;
    out = observe(&st, input(355, 305, -110000, 0, 400), stripe);
    assert(out.exit_confirmations == 1);
    out = tick(&st, 487, 450, -110000, 0, 400);
    assert(out.phase == PHOTO_RECOVERY && out.exit_confirmations == 0);
    out = tick(&st, 500, 552, -110000, 0, 400);
    assert(out.phase == PHOTO_FAULT && out.reason == PHOTO_REASON_EXIT_LIMIT);
}

static void test_slow_exit_pair_with_pivot_preview(void)
{
    RoutePlanState st;
    begin_turn(&st, left_plan, 160000);
    RoutePhotoObservation preview = {
        .frame_seq = 6, .captured_ms = 265, .capture_odo = mygo_mm_to_counts(263),
        .capture_heading_mdeg = -119000, .exit_heading_mdeg = -110000,
        .exit_far = 1, .exit_near = 1
    };
    RoutePhotoCommand out = observe(&st, input(325, 297, -118000, 60000, 530), preview);
    assert(out.phase == PHOTO_PIVOT && out.exit_confirmations == 1 && st.step_idx == 0);
    out = tick(&st, 335, 303, -110000, 30000, 530);
    assert(out.phase == PHOTO_RECOVERY && !st.photo.exit_near);
    out = tick(&st, 408, 335, -110000, 0, 450);
    assert(out.phase == PHOTO_RECOVERY && out.exit_confirmations == 0 &&
           out.mean_mm_s <= (int)(1000.f * vm_turn_speed()));

    RoutePhotoObservation second = preview;
    second.frame_seq = 7;
    second.captured_ms = 350;
    second.capture_heading_mdeg = -110000;
    second.capture_odo = mygo_mm_to_counts(310);
    RoutePhotoInput in = input(410, 336, -110000, 0, 450);
    in.exit_progress_valid = 1;
    in.exit_progress_mm = 75;
    out = observe(&st, in, second);
    assert(out.phase == PHOTO_TERMINAL && out.exit_confirmations == 2);
    assert(st.step_idx == 1 && st.photo.exit_capture_ms == 350);
    assert(st.photo.completed_turns == 1);
}

static void test_terminal_overrun_and_counter_wrap(void)
{
    RoutePlanState st;
    route_plan_init(&st, &left_plan[1], 1, mygo_mm_to_counts(120), 0);
    RoutePhotoCommand out = tick(&st, 200, 605, 0, 0, 400);
    assert(out.phase == PHOTO_FAULT && out.reason == PHOTO_REASON_STOP_LIMIT && !st.finished);
    assert(MYGO_NUMBERED_PHOTO_PLAN[MYGO_NUMBERED_PHOTO_STEP_COUNT - 1].dist_mm == 2556);

    route_plan_init(&st, left_plan, 2, 0, 0);
    out = observe(&st, input(4, 40, 0, 0, 300),
                  corner(UINT32_MAX, UINT32_MAX - 10, 32, 0, PORT_DOWN | PORT_LEFT, 105, 1));
    assert(out.phase == PHOTO_APPROACH && st.photo.corner_frames == 1);
    out = observe(&st, input(25, 48, 0, 0, 300),
                  corner(0, 11, 43, 0, PORT_DOWN | PORT_LEFT, 94, 1));
    assert(out.phase == PHOTO_PIVOT && st.photo.corner_frame_seq == 0);
}

static void test_weak_candidate_anti_hijack(void)
{
    RoutePlanState st;
    route_plan_init(&st, left_plan, 2, 0, 0);
    /* 先跟踪到 300 mm 处远端候选（仅 1 帧） */
    RoutePhotoCommand out = observe(&st, input(20, 20, 0, 0, 1000),
                                    corner(1, 10, 0, 0, PORT_DOWN | PORT_LEFT, 300, 1));
    assert(out.phase == PHOTO_APPROACH && st.photo.corner_frames == 1);

    /* 单帧近处突发伪目标使距离骤缩至危险区 (< 115 mm)：仅写入备用槽，不得覆写主候选或报故障 6 */
    out = observe(&st, input(40, 40, 0, 0, 1000),
                  corner(2, 35, 40, 0, PORT_DOWN | PORT_LEFT, 30, 1));
    assert(out.phase == PHOTO_APPROACH && out.reason != PHOTO_REASON_BRAKING_WINDOW);
    assert(st.photo.corner_frame_seq == 1 && st.photo.alt_corner_frames == 1);

    /* 下一帧恢复远端真弯跟踪，备用槽自动清空并顺利完成双帧确认 */
    out = observe(&st, input(60, 60, 0, 0, 1000),
                  corner(3, 55, 60, 0, PORT_DOWN | PORT_LEFT, 240, 1));
    assert(out.phase == PHOTO_APPROACH && st.photo.corner_frames == 2);
    assert(st.photo.corner_frame_seq == 3 && st.photo.alt_corner_frames == 0);
}

static void test_elegant_pivot_profile(void)
{
    RoutePlanState st;
    begin_turn(&st, left_plan, 0);
    /* 首拍（elapsed = 0 ms）：采用 9ad4274 基于侧向加速度推导的 vm_turn_speed() */
    const int arc_speed = (int)lroundf(1000.f * vm_turn_speed());
    RoutePhotoCommand first_tick = tick(&st, 154, 190, 0, 0, 650);
    assert(first_tick.phase == PHOTO_PIVOT && first_tick.mean_mm_s == arc_speed);
    assert(first_tick.yaw_ref_mdeg_s > 0);

    /* 弯中过半（remaining = 45°） */
    RoutePhotoCommand mid_tick = tick(&st, 274, 240, 45000, 350000, 650);
    assert(mid_tick.phase == PHOTO_PIVOT && mid_tick.mean_mm_s == arc_speed);
    assert(mid_tick.yaw_ref_mdeg_s > 200000);

    /* 弯末收口（remaining = 10°）：偏航角速率按角减速度包络柔和收敛 */
    RoutePhotoCommand late_tick = tick(&st, 350, 275, 80000, 150000, 560);
    assert(late_tick.phase == PHOTO_PIVOT && late_tick.mean_mm_s == arc_speed);
    assert(late_tick.yaw_ref_mdeg_s > 0 && late_tick.yaw_ref_mdeg_s < mid_tick.yaw_ref_mdeg_s);

    /* 到位且角速率衰减至稳态门槛内后无过冲切入 PHOTO_RECOVERY */
    RoutePhotoCommand settle_tick = tick(&st, 390, 290, 88500, 25000, 460);
    assert(settle_tick.phase == PHOTO_RECOVERY && settle_tick.reason == PHOTO_REASON_TURN_SETTLED);
}

/* 日志中的 7 号端口掩码表示来路、前向和左支路。该路口应直穿，下一处尽头才左转。 */
static void test_competition_junction_order(void)
{
    const RouteStep *plan = MYGO_NUMBERED_PHOTO_PLAN;
    const int count = MYGO_NUMBERED_PHOTO_STEP_COUNT;
    const char *turns = "LLLRLLLLLRRLLRLRRRLLLL";
    int heading = 0;
    for (int i = 0; i < count - 1; ++i) {
        if (i == 1) {
            assert(plan[i].action == ROUTE_STRAIGHT && plan[i].target_heading_mdeg == heading);
            continue;
        }
        assert(*turns && plan[i].action == (*turns == 'L' ? ROUTE_LEFT : ROUTE_RIGHT));
        heading = (heading + (*turns++ == 'L' ? 90000 : 270000)) % 360000;
        assert(plan[i].target_heading_mdeg == heading);
    }
    assert(!*turns && heading == 0);
    assert(plan[count - 2].forbidden_ports == PORT_UP);
    assert(plan[count - 1].action == ROUTE_STOP && plan[count - 1].dist_mm == 2556);

    const int left = PORT_DOWN | PORT_LEFT;
    const int fork = left | PORT_UP;
    RoutePlanState st;
    route_plan_init(&st, plan, count, 0, 0);
    st.step_idx = 1;
    st.photo.completed_turns = 1;
    st.photo.reference_heading_mdeg = 90000;
    RoutePhotoObservation obs = corner(1, 15, 480, 90000, left, 130, 1);
    obs.step_idx = 1;
    RoutePhotoCommand out = observe(&st, input(20, 485, 90000, 0, 1000), obs);
    assert(out.phase == PHOTO_STRAIGHT); /* 两端口左弯不能完成三岔直穿步骤 */
    obs = corner(2, 35, 500, 90000, fork, 110, 1);
    obs.step_idx = 1;
    out = observe(&st, input(40, 505, 90000, 0, 1000), obs);
    assert(out.phase == PHOTO_APPROACH && st.step_idx == 1 && !st.executing_turn);
    obs = corner(3, 55, 540, 90000, fork, 70, 1);
    obs.step_idx = 1;
    out = observe(&st, input(60, 545, 90000, 0, 650), obs);
    assert(out.phase == PHOTO_APPROACH && st.photo.corner_frames == 2);
    out = tick(&st, 140, 580, 90000, 0, 450);
    assert(out.phase == PHOTO_STRAIGHT && out.reason == PHOTO_REASON_STRAIGHT_PASSED &&
           st.step_idx == 2 && !st.executing_turn);
    assert(st.photo.completed_turns == 1 && out.yaw_ref_mdeg_s == 0);

    obs = corner(4, 135, 590, 90000, left, 55, 1);
    obs.step_idx = 2;
    out = observe(&st, input(140, 595, 90000, 0, 650), obs);
    assert(out.phase == PHOTO_STRAIGHT); /* 同一岔口前向端口漏检时仍不能再次接管 */
    obs = corner(5, 155, 1710, 90000, fork, 150, 1);
    obs.step_idx = 2;
    out = observe(&st, input(160, 1720, 90000, 0, 650), obs);
    assert(out.phase == PHOTO_STRAIGHT); /* 远处三岔也不能匹配尽头左转 */
    obs = corner(6, 175, 1730, 90000, left, 130, 1);
    obs.step_idx = 2;
    out = observe(&st, input(180, 1740, 90000, 0, 650), obs);
    assert(out.phase == PHOTO_APPROACH);
    obs = corner(7, 195, 1740, 90000, left, 120, 1);
    obs.step_idx = 2;
    out = observe(&st, input(200, 1750, 90000, 0, 650), obs);
    assert(out.phase == PHOTO_PIVOT && out.exit_heading_mdeg == 180000);
    assert(st.photo.completed_turns == 1);
}

/* 同一弯心的前向证据缺失或冲突后，旧的双帧确认不能继续授权起转。 */
static void test_junction_evidence_changes(void)
{
    RoutePlanState st;
    const RouteStep *end_left = &MYGO_NUMBERED_PHOTO_PLAN[2];
    const int left = PORT_DOWN | PORT_LEFT;
    route_plan_init(&st, end_left, 1, 0, 0);
    RoutePhotoObservation obs = corner(1, 10, 0, 0, left, 300, 1);
    obs.junction.clear_ports = 0;
    assert(route_plan_photo_candidate_priority(&st, &obs) == 0);
    RoutePhotoCommand out = observe(&st, input(15, 5, 0, 0, 650), obs);
    assert(out.phase == PHOTO_STRAIGHT); /* 未检出前向线不足以确认尽头 */
    obs = corner(2, 30, 100, 0, left, 200, 1);
    assert(route_plan_photo_candidate_priority(&st, &obs) == 1);
    RoutePhotoObservation wrong_heading = obs;
    wrong_heading.capture_heading_mdeg = 30000;
    assert(route_plan_photo_candidate_priority(&st, &wrong_heading) == 0);
    RouteStep gated_step = *end_left;
    gated_step.dist_mm = 800; /* center at 300 mm is outside the default +/-250 mm window */
    RoutePlanState gated;
    route_plan_init(&gated, &gated_step, 1, 0, 0);
    assert(route_plan_photo_candidate_priority(&gated, &obs) == 0);
    out = observe(&st, input(35, 105, 0, 0, 650), obs);
    assert(out.phase == PHOTO_APPROACH);
    out = observe(&st, input(55, 155, 0, 0, 650), corner(3, 50, 150, 0, left, 150, 1));
    assert(out.phase == PHOTO_APPROACH && st.photo.corner_frames == 2);
    obs = corner(4, 70, 157, 0, left, 143, 1);
    obs.junction.clear_ports = 0;
    assert(route_plan_photo_candidate_priority(&st, &obs) == 2);
    RoutePhotoObservation exact = obs;
    exact.junction.clear_ports = PORT_UP;
    assert(route_plan_photo_candidate_priority(&st, &exact) == 3);
    assert(route_plan_photo_junction_matches(end_left, &exact));
    assert(!route_plan_photo_junction_matches(end_left, &obs));
    out = observe(&st, input(75, 159, 0, 0, 650), obs);
    assert(out.phase == PHOTO_APPROACH && st.photo.corner_frames == 2 && !st.executing_turn);
    out = observe(&st, input(95, 176, 0, 0, 0), corner(5, 90, 175, 0, left, 125, 1));
    assert(out.phase == PHOTO_APPROACH && st.photo.corner_frames == 2);
    obs = corner(6, 110, 192, 0, left | PORT_UP, 108, 1);
    assert(route_plan_photo_candidate_priority(&st, &obs) == 2);
    out = observe(&st, input(115, 192, 0, 0, 0), obs);
    assert(out.phase == PHOTO_APPROACH && !st.executing_turn && st.photo.corner_frames == 2);
    assert(st.photo.corner_obscured && out.mean_mm_s == 0);
    out = observe(&st, input(135, 193, 0, 0, 0), corner(7, 130, 193, 0, left, 107, 1));
    assert(out.phase == PHOTO_APPROACH && st.photo.corner_frames == 1);
    out = observe(&st, input(155, 194, 0, 0, 0), corner(8, 150, 194, 0, left, 106, 1));
    assert(out.phase == PHOTO_PIVOT);
}

static RoutePlanState lock_competition_straight(void)
{
    RoutePlanState st;
    route_plan_init(&st, MYGO_NUMBERED_PHOTO_PLAN, MYGO_NUMBERED_PHOTO_STEP_COUNT, 0, 0);
    st.step_idx = 1;
    st.photo.completed_turns = 1;
    st.photo.reference_heading_mdeg = 90000;
    const int fork = PORT_DOWN | PORT_LEFT | PORT_UP;
    RoutePhotoObservation obs = corner(1, 35, 510, 90000, fork, 100, 1);
    obs.step_idx = 1;
    obs.junction_error_mm = 25;
    observe(&st, input(40, 512, 90000, 0, 450), obs);
    obs = corner(2, 55, 520, 90000, fork, 90, 1);
    obs.step_idx = 1;
    obs.junction_error_mm = 25;
    RoutePhotoCommand out = observe(&st, input(60, 522, 90000, 0, 450), obs);
    assert(out.phase == PHOTO_APPROACH && out.mean_mm_s == 2000 && st.photo.straight_locked);
    return st;
}

static void test_straight_dropout_and_nearby_bend(void)
{
    RoutePlanState st = lock_competition_straight();
    RoutePhotoObservation obs = {.frame_seq = 3, .captured_ms = 195, .step_idx = 1};
    RoutePhotoCommand out = observe(&st, input(200, 565, 90000, 0, 450), obs);
    assert(out.phase == PHOTO_APPROACH && out.mean_mm_s == 2000 && st.step_idx == 1);
    out = tick(&st, 315, 580, 90000, 0, 950);
    assert(out.phase == PHOTO_STRAIGHT && out.reason == PHOTO_REASON_STRAIGHT_PASSED &&
           st.step_idx == 2 && st.photo.completed_turns == 1);

    const int left = PORT_DOWN | PORT_LEFT;
    /* 旧岔口估计偏移 55 mm，即便误报前向无路也不能推进。 */
    obs = corner(4, 330, 584, 90000, left, 81, 1);
    obs.step_idx = 2;
    obs.junction_error_mm = 25;
    assert(route_plan_photo_candidate_priority(&st, &obs) == 0);
    out = observe(&st, input(335, 586, 90000, 0, 450), obs);
    assert(out.phase == PHOTO_STRAIGHT && st.photo.corner_frames == 0);

    /* 真实弯在旧岔心之后 90 mm，位置分离且有强端口证据，正常走双帧确认。 */
    obs = corner(5, 350, 593, 90000, left, 107, 0);
    obs.step_idx = 2;
    obs.junction_error_mm = 25;
    assert(route_plan_photo_candidate_priority(&st, &obs) == 0);
    out = observe(&st, input(355, 595, 90000, 0, 450), obs);
    assert(out.phase == PHOTO_STRAIGHT && st.photo.corner_frames == 0);
    obs.frame_seq = 6;
    obs.captured_ms = 370;
    obs.capture_odo = mygo_mm_to_counts(602);
    obs.junction_range_mm = 98;
    obs.junction_strong = 1;
    assert(route_plan_photo_candidate_priority(&st, &obs) == 1);
    out = observe(&st, input(375, 604, 90000, 0, 450), obs);
    assert(out.phase == PHOTO_APPROACH && st.photo.corner_frames == 1);
    obs.frame_seq = 7;
    obs.captured_ms = 390;
    obs.capture_odo = mygo_mm_to_counts(611);
    obs.junction_range_mm = 89;
    out = observe(&st, input(395, 613, 90000, 0, 450), obs);
    assert(out.phase == PHOTO_PIVOT && st.step_idx == 2 && out.exit_heading_mdeg == 180000);
}

static void test_straight_crossing_protection(void)
{
    RoutePlanState locked = lock_competition_straight();
    RoutePlanState st = locked;
    RoutePhotoInput in = input(200, 580, 90000, 0, 450);
    in.line_valid = 0;
    RoutePhotoCommand out = route_plan_tick_photo(&st, &in);
    assert(out.phase == PHOTO_APPROACH && out.mean_mm_s == 0 && st.step_idx == 1);
    in.line_valid = 1;
    in.yaw_valid = 0;
    out = route_plan_tick_photo(&st, &in);
    assert(out.mean_mm_s == 0 && st.step_idx == 1);
    out = tick(&st, 220, 580, 110000, 0, 0);
    assert(out.mean_mm_s == 0 && st.step_idx == 1);
    out = tick(&st, 710, 580, 90000, 0, 0);
    assert(out.phase == PHOTO_FAULT && out.reason == PHOTO_REASON_STRAIGHT_LIMIT && st.step_idx == 1);

    st = locked;
    out = tick(&st, 200, 715, 90000, 0, 450);
    assert(out.phase == PHOTO_FAULT && out.reason == PHOTO_REASON_STRAIGHT_LIMIT && st.step_idx == 1);

    st = locked;
    RoutePhotoObservation obs = corner(3, 75, 529, 90000, PORT_DOWN | PORT_LEFT, 81, 1);
    obs.step_idx = 1;
    obs.junction_error_mm = 25;
    assert(route_plan_photo_candidate_priority(&st, &obs) == 3);
    out = observe(&st, input(80, 531, 90000, 0, 450), obs);
    assert(out.phase == PHOTO_FAULT && out.reason == PHOTO_REASON_STRAIGHT_CONFLICT && st.step_idx == 1);
}

static void test_shared_braking_envelope(void)
{
    const int entry = SPEED_PROFILE_TURN_MM_S;
    const int room = 100;
    const unsigned lag = SPEED_PROFILE_BRAKE_LAG_MS;
    const int command = speed_profile_brake_limit_mm_s(entry, room, lag);
    const int budget = entry * entry + 2 * SPEED_PROFILE_BRAKE_MM_S2 * room;
    const int lag_term = 2 * SPEED_PROFILE_BRAKE_MM_S2 * (int)lag / 1000;
    assert(command * (command + lag_term) <= budget);
    assert((command + 1) * (command + 1 + lag_term) > budget);
    assert(speed_profile_brake_limit_mm_s(entry, room, lag + 30) < command);
    assert(speed_profile_brake_limit_mm_s(entry, room - 20, lag) < command);
    assert(speed_profile_brake_limit_for_speed_mm_s(entry, room, lag, 1400) < command);
    assert(speed_profile_brake_limit_for_speed_mm_s(0, 10, lag, 1400) == 0);
    assert(speed_profile_brake_limit_mm_s(entry, -1, lag) == entry);
}

static void test_prior_braking_and_relocalization(void)
{
    const RouteStep prior_plan[2] = {
        {ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, 1200, 250, 250, 90000, 0, 0},
        {ROUTE_STOP, 0, SEG_NONE, 500, 0, 0, 90000, 0, 0},
    };
    RoutePlanState st;
    route_plan_init(&st, prior_plan, 2, 0, 0);
    assert(st.photo.prior_anchored == 1 && st.photo.reloc_count == 0);

    RoutePhotoInput hi = input(20, 600, 0, 0, 1200);
    hi.cruise_mm_s = 3000;
    hi.observe_limit_mm_s = 3000;
    const RoutePhotoCommand farther = route_plan_tick_photo(&st, &hi);
    hi.now_ms = 22;
    hi.odo = mygo_mm_to_counts(700);
    RoutePhotoCommand out = route_plan_tick_photo(&st, &hi);
    assert(out.phase == PHOTO_STRAIGHT && out.mean_mm_s > 0 &&
           out.mean_mm_s < farther.mean_mm_s && farther.mean_mm_s < hi.cruise_mm_s);

    out = observe(&st, input(40, 1000, 0, 0, 900),
                  corner(1, 38, 990, 0, PORT_DOWN | PORT_LEFT, 250, 1));
    assert(out.phase == PHOTO_APPROACH);
    out = observe(&st, input(60, 1040, 0, 0, 800),
                  corner(2, 58, 1030, 0, PORT_DOWN | PORT_LEFT, 210, 1));
    assert(st.photo.prior_anchored == 1 && st.photo.reloc_count >= 1);

    RoutePlanState drifted;
    route_plan_init(&drifted, prior_plan, 2, 0, 0);
    out = observe(&drifted, input(40, 1050, 0, 0, 900),
                  corner(1, 38, 1040, 0, PORT_DOWN | PORT_LEFT, 300, 1));
    out = observe(&drifted, input(60, 1090, 0, 0, 800),
                  corner(2, 58, 1080, 0, PORT_DOWN | PORT_LEFT, 260, 1));
    assert(drifted.photo.prior_anchored == 0 && drifted.photo.reloc_count == 0);
}

static void test_bend9_and_bend21_route_guards(void)
{
    assert(MYGO_NUMBERED_PHOTO_PLAN[9].forbidden_ports == PORT_UP);
    assert(MYGO_NUMBERED_PHOTO_PLAN[13].forbidden_ports == 0);
    assert(MYGO_NUMBERED_PHOTO_PLAN[21].forbidden_ports == PORT_UP);

    /* 第 21 弯：禁止 PORT_UP，拒收内支路 T 岔 (ports=7)，仅接受确认前向无路的外侧左弯 (ports=3, clear_ports=PORT_UP) */
    RoutePlanState st21;
    route_plan_init(&st21, MYGO_NUMBERED_PHOTO_PLAN, MYGO_NUMBERED_PHOTO_STEP_COUNT, 0, 0);
    st21.step_idx = 21;
    st21.photo.reference_heading_mdeg = 180000;
    RoutePhotoObservation obs21_inner = corner(1, 20, 100, 180000, PORT_DOWN | PORT_LEFT | PORT_UP, 200, 1);
    obs21_inner.step_idx = 21;
    assert(route_plan_photo_candidate_priority(&st21, &obs21_inner) == 0);
    RoutePhotoCommand out = observe(&st21, input(25, 105, 180000, 0, 1000), obs21_inner);
    assert(out.phase == PHOTO_STRAIGHT && st21.step_idx == 21);

    RoutePhotoObservation obs21_outer = corner(2, 40, 200, 180000, PORT_DOWN | PORT_LEFT, 220, 1);
    obs21_outer.step_idx = 21;
    obs21_outer.junction.clear_ports = PORT_UP;
    assert(route_plan_photo_candidate_priority(&st21, &obs21_outer) == 1);
    out = observe(&st21, input(45, 205, 180000, 0, 1000), obs21_outer);
    assert(out.phase == PHOTO_APPROACH && st21.photo.corner_frames == 1);

    /* 第 9 弯：禁止 PORT_UP，拒收 ports=15/7 与未证实前向无路的近距离截断 ports=11 (clear_ports=0) */
    RoutePlanState st9;
    route_plan_init(&st9, MYGO_NUMBERED_PHOTO_PLAN, MYGO_NUMBERED_PHOTO_STEP_COUNT, 0, 0);
    st9.step_idx = 9;
    st9.photo.reference_heading_mdeg = 180000;
    const int bad9_ports[] = {15, 7, 11};
    for (unsigned i = 0; i < sizeof bad9_ports / sizeof bad9_ports[0]; ++i) {
        RoutePhotoObservation obs9_bad = corner(10u + i, 20u + 20u * i, 100, 180000, bad9_ports[i], 200, 1);
        obs9_bad.step_idx = 9;
        if (bad9_ports[i] == 11) obs9_bad.junction.clear_ports = 0;
        assert(route_plan_photo_candidate_priority(&st9, &obs9_bad) == 0);
        out = observe(&st9, input(25u + 20u * i, 105, 180000, 0, 1000), obs9_bad);
        assert(out.phase == PHOTO_STRAIGHT);
    }

    /* 即使在 forbidden_ports = 0 时，repeats_exit() 也应拦截重入已驶过直道的 ports=15 与 ports=11 多支路路口 */
    const RouteStep repeat_step = {ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, 0, 0, 0, 0, 0, 0};
    RoutePlanState st_rep;
    route_plan_init(&st_rep, &repeat_step, 1, 0, 0);
    st_rep.photo.leg_count = 1;
    st_rep.photo.driven_legs[0].x0 = 0.f;
    st_rep.photo.driven_legs[0].y0 = 0.f;
    st_rep.photo.driven_legs[0].x1 = 1000.f;
    st_rep.photo.driven_legs[0].y1 = 0.f;
    const int rep_ports[] = {15, 11};
    for (unsigned i = 0; i < sizeof rep_ports / sizeof rep_ports[0]; ++i) {
        RoutePhotoObservation rep_obs = corner(30u + i, 20u + 20u * i, 100, 270000, rep_ports[i], 200, 1);
        rep_obs.capture_heading_mdeg = 0;
        rep_obs.junction_x_mm = 500.f;
        rep_obs.junction_y_mm = 0.f;
        assert(route_plan_photo_candidate_priority(&st_rep, &rep_obs) == 0);
        out = observe(&st_rep, input(25u + 20u * i, 105, 0, 0, 1000), rep_obs);
        assert(out.phase == PHOTO_STRAIGHT);
    }

    /* 第 10 弯 (SEG_ALLOW_REENTRY)：允许沿正东方向合法复入第 4->5 弯已驶直道的 T 字右转口 (ports=11) */
    RoutePlanState st10;
    route_plan_init(&st10, MYGO_NUMBERED_PHOTO_PLAN, MYGO_NUMBERED_PHOTO_STEP_COUNT, 0, 0);
    st10.step_idx = 10;
    st10.photo.reference_heading_mdeg = 270000;
    st10.photo.leg_count = 1;
    st10.photo.driven_legs[0].x0 = 830.f;
    st10.photo.driven_legs[0].y0 = 1065.f;
    st10.photo.driven_legs[0].x1 = 2040.f;
    st10.photo.driven_legs[0].y1 = 1065.f;
    RoutePhotoObservation obs10 = corner(40u, 20u, 100, 270000, PORT_DOWN | PORT_LEFT | PORT_RIGHT, 220, 1);
    obs10.step_idx = 10;
    obs10.junction_x_mm = 1351.f;
    obs10.junction_y_mm = 1065.f;
    assert(MYGO_NUMBERED_PHOTO_PLAN[10].seg_flags & SEG_ALLOW_REENTRY);
    assert(route_plan_photo_candidate_priority(&st10, &obs10) == 1);
    out = observe(&st10, input(25u, 105, 270000, 0, 1000), obs10);
    assert(out.phase == PHOTO_APPROACH && st10.photo.corner_frames == 1);
}

static void test_confirmed_turn_perception_alive_and_fault_injection(void)
{
    /* 1. 弯心双帧强确认后，端口因靠近裁切暂失 (ports=0 或 UNCERTAIN)，但相机仍出新帧且未失线 -> 正常起转 */
    RoutePlanState st_ok;
    route_plan_init(&st_ok, right_plan, 2, 0, 0);
    RoutePhotoObservation f1 = corner(1, 10, 0, 0, PORT_DOWN | PORT_RIGHT, 200, 1);
    RoutePhotoObservation f2 = corner(2, 30, 20, 0, PORT_DOWN | PORT_RIGHT, 180, 1);
    RoutePhotoCommand out = observe(&st_ok, input(15, 5, 0, 0, 700), f1);
    assert(out.phase == PHOTO_APPROACH);
    out = observe(&st_ok, input(35, 25, 0, 0, 700), f2);
    assert(out.phase == PHOTO_APPROACH && st_ok.photo.corner_frames == 2 && st_ok.photo.corner_strong);

    RoutePhotoObservation crop_uncertain = corner(3, 145, 55, 0, PORT_DOWN | PORT_RIGHT, 145, 1);
    crop_uncertain.junction.clear_ports = 0;
    out = observe(&st_ok, input(150, 58, 0, 0, 680), crop_uncertain);
    assert(out.phase == PHOTO_APPROACH && !st_ok.photo.corner_obscured);

    RoutePhotoObservation blank_ports = {
        .frame_seq = 4, .captured_ms = 165, .uncertainty_ms = 5,
        .capture_odo = mygo_mm_to_counts(68), .capture_heading_mdeg = 0
    };
    out = observe(&st_ok, input(180, 78, 0, 0, 680), blank_ports);
    assert(out.phase == PHOTO_PIVOT && out.reason == PHOTO_REASON_TURN_ENTER);

    /* 2. 双帧强确认后相机断联/卡死（停止提交新帧），虽在 240 ms 历史窗内但存活窗过期 -> 刹停禁转 */
    RoutePlanState st_freeze;
    route_plan_init(&st_freeze, right_plan, 2, 0, 0);
    observe(&st_freeze, input(15, 5, 0, 0, 700), f1);
    observe(&st_freeze, input(35, 25, 0, 0, 700), f2);
    out = tick(&st_freeze, 180, 85, 0, 0, 650);
    assert(out.phase == PHOTO_APPROACH && out.mean_mm_s == 0 && out.reason == PHOTO_REASON_BRAKING_WINDOW);

    /* 3. 双帧强确认后重复提交相同 frame_seq，存活窗到期后同样禁止起转 */
    RoutePlanState st_dup;
    route_plan_init(&st_dup, right_plan, 2, 0, 0);
    observe(&st_dup, input(15, 5, 0, 0, 700), f1);
    observe(&st_dup, input(35, 25, 0, 0, 700), f2);
    RoutePhotoObservation dup = f2;
    dup.captured_ms = 165;
    out = observe(&st_dup, input(180, 85, 0, 0, 650), dup);
    assert(out.phase == PHOTO_APPROACH && out.mean_mm_s == 0 && out.reason == PHOTO_REASON_BRAKING_WINDOW);

    /* 4. 整车失线 (line_valid = 0)：无论 fresh=1 还是 fresh=0+新帧，均必须刹停禁转 */
    RoutePlanState st_noline_fresh;
    route_plan_init(&st_noline_fresh, right_plan, 2, 0, 0);
    observe(&st_noline_fresh, input(15, 5, 0, 0, 700), f1);
    observe(&st_noline_fresh, input(35, 25, 0, 0, 700), f2);
    RoutePhotoInput in_noline_fresh = input(90, 85, 0, 0, 650);
    in_noline_fresh.line_valid = 0;
    out = route_plan_tick_photo(&st_noline_fresh, &in_noline_fresh);
    assert(out.phase == PHOTO_APPROACH && out.mean_mm_s == 0 && out.reason == PHOTO_REASON_BRAKING_WINDOW);

    RoutePlanState st_noline_stale;
    route_plan_init(&st_noline_stale, right_plan, 2, 0, 0);
    observe(&st_noline_stale, input(15, 5, 0, 0, 700), f1);
    observe(&st_noline_stale, input(35, 25, 0, 0, 700), f2);
    RoutePhotoInput in_noline_stale = input(180, 85, 0, 0, 650);
    in_noline_stale.line_valid = 0;
    out = observe(&st_noline_stale, in_noline_stale, blank_ports);
    assert(out.phase == PHOTO_APPROACH && out.mean_mm_s == 0 && out.reason == PHOTO_REASON_BRAKING_WINDOW);
}

static void test_prior_learning_and_multistep_straight_through(void)
{
    const RouteStep learn_plan[3] = {
        {ROUTE_STRAIGHT, PORT_DOWN | PORT_UP | PORT_LEFT, SEG_NONE, 0, 200, 200, 0, 0, 0},
        {ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, 0, 200, 200, 90000, 0, 0},
        {ROUTE_STOP, 0, SEG_NONE, 500, 0, 0, 90000, 0, 0},
    };
    RoutePlanState st;
    route_plan_init(&st, learn_plan, 3, 0, 0);

    RoutePhotoObservation obs0 = corner(1, 20, 400, 0, PORT_DOWN | PORT_UP | PORT_LEFT, 140, 1);
    RoutePhotoObservation obs1 = corner(2, 40, 420, 0, PORT_DOWN | PORT_UP | PORT_LEFT, 120, 1);
    RoutePhotoCommand out = observe(&st, input(25, 405, 0, 0, 1000), obs0);
    assert(out.phase == PHOTO_APPROACH);
    out = observe(&st, input(45, 425, 0, 0, 1000), obs1);
    assert(st.photo.straight_locked == 1);
    out = tick(&st, 95, 510, 0, 0, 1000);
    assert(st.step_idx == 1 && st.learned.valid[0] == 1U && st.learned.dist_mm[0] == 540);

    /* 载入首圈学习剖面（含长直穿+后续左转）：直穿段不再刹到 450 mm/s，远距时激活 drs_eligible */
    RoutePriorProfile learned_prior = st.learned;
    learned_prior.dist_mm[1] = 2200;
    learned_prior.valid[1] = 1U;
    learned_prior.count = 2;

    RoutePlanState st2;
    route_plan_init(&st2, learn_plan, 3, 0, 0);
    route_plan_load_prior(&st2, &learned_prior);
    assert(st2.photo.prior_anchored == 1);
    RoutePhotoInput hi = input(20, 200, 0, 0, 2400);
    hi.cruise_mm_s = 3000;
    hi.observe_limit_mm_s = 3000;
    out = route_plan_tick_photo(&st2, &hi);
    assert(out.phase == PHOTO_STRAIGHT && out.mean_mm_s >= 2800 && out.drs_eligible == 1);
    assert(out.remaining_turn_mm == (540 - 200 + 2200));

    /* 靠近最终左转刹车窗时 drs_eligible 提前关闭以便预充负压 */
    RoutePlanState st_near = st2;
    st_near.step_idx = 1;
    st_near.step_start_odo = 0;
    RoutePhotoInput near_in = input(20, 1700, 0, 0, 2000);
    near_in.cruise_mm_s = 3000;
    near_in.observe_limit_mm_s = 3000;
    out = route_plan_tick_photo(&st_near, &near_in);
    assert(out.remaining_turn_mm == 500 && out.drs_eligible == 0 && out.mean_mm_s < 2000);
}

static void test_fan_coupled_turn_and_brake_envelope(void)
{
    const float v35 = vm_turn_speed_at(0.35f);
    const float v65 = vm_turn_speed_at(0.65f);
    assert(fabsf(v35 - vm_turn_speed()) < 1e-6f);
    assert(v65 > v35);
    assert(fabsf(v65 - fminf(sqrtf(vm_lateral_limit_at(.65f) * car_model.radius),
                            car_model.yaw_max * car_model.radius)) < 1e-6f);

    const float b35 = vm_brake_envelope_at(0.60f, 1.5f, v35, 0.03f, 0.35f);
    const float b65 = vm_brake_envelope_at(0.60f, 1.5f, v65, 0.03f, 0.65f);
    assert(fabsf(b35 - vm_brake_envelope(0.60f, 1.5f, v35, 0.03f)) < 1e-6f);
    assert(b65 > b35);
    assert(fabsf(b65*b65 - (v65*v65 + 2.f*vm_brake_limit_at(.65f)*
                           (.60f-1.5f*(car_model.lag+.03f)))) < 1e-5f);
}

int main(void)
{
    RoutePlanState prior;
    route_plan_init(&prior, MYGO_NUMBERED_PHOTO_PLAN, MYGO_NUMBERED_PHOTO_STEP_COUNT, 0, 0);
    RoutePriorProfile profile = {0};
    profile.count = MYGO_NUMBERED_PHOTO_STEP_COUNT;
    profile.valid[0] = 1;
    profile.dist_mm[0] = 500;
    route_plan_load_prior(&prior, &profile);
    assert(route_plan_in_window(&prior, mygo_mm_to_counts(300)));
    assert(route_plan_in_window(&prior, mygo_mm_to_counts(700)));
    assert(!route_plan_in_window(&prior, mygo_mm_to_counts(800)));
    RoutePhotoCommand overrun = tick(&prior, 10, 510, 0, 0, 1800);
    assert(overrun.remaining_turn_mm < 0 && overrun.mean_mm_s <= (int)lroundf(1000.f * vm_turn_speed()));
    tick(&prior, 20, 600, 0, 0, 1800);
    assert(!prior.photo.prior_anchored);

    const RouteStep close_plan[] = {
        {ROUTE_STRAIGHT, PORT_DOWN|PORT_UP, SEG_NONE, 500, 0, 0, 0, 0, 0},
        {ROUTE_LEFT, PORT_DOWN|PORT_LEFT, SEG_NONE, 150, 0, 0, 90000, 0, 0}
    };
    route_plan_init(&prior, close_plan, 2, 0, 0);
    RoutePhotoCommand straight = tick(&prior, 10, 400, 0, 0, 1800);
    prior.photo.phase = PHOTO_APPROACH;
    prior.photo.phase_start_ms = 10;
    prior.photo.phase_start_odo = mygo_mm_to_counts(400);
    prior.photo.corner_odo = mygo_mm_to_counts(500);
    prior.photo.corner_capture_ms = 10;
    RoutePhotoCommand approach = tick(&prior, 11, 400, 0, 0, 1800);
    assert(approach.mean_mm_s == straight.mean_mm_s && approach.mean_mm_s < 1800);
    prior.photo.straight_locked = 1;
    RoutePhotoCommand locked = tick(&prior, 12, 400, 0, 0, 1800);
    assert(locked.mean_mm_s <= straight.mean_mm_s);
    test_shared_braking_envelope();
    test_prior_braking_and_relocalization();
    test_prior_learning_and_multistep_straight_through();
    test_fan_coupled_turn_and_brake_envelope();
    test_bend9_and_bend21_route_guards();
    test_confirmed_turn_perception_alive_and_fault_injection();
    test_braking_and_wrong_corner();
    test_turn_budget_and_mirrored_settle();
    test_exit_and_terminal();
    test_exit_qualification_and_travel_limit();
    test_slow_exit_pair_with_pivot_preview();
    test_terminal_overrun_and_counter_wrap();
    test_weak_candidate_anti_hijack();
    test_elegant_pivot_profile();
    test_competition_junction_order();
    test_junction_evidence_changes();
    test_straight_dropout_and_nearby_bend();
    test_straight_crossing_protection();
    puts("photo route regression passed");
    return 0;
}
