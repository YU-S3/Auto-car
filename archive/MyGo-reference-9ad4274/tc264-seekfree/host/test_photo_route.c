/**
 * @file test_photo_route.c
 * @brief 照片路线规划器单元测试：验证候选路口制动、镜像双帧收角、出弯双帧确认与末段投影停车。
 */
#include "../control/camera_geom.h"
#include "../control/route_plan.h"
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
    assert(out.mean_mm_s > 0 && out.mean_mm_s < 2000); /* Outside the turn window, still braking. */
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
    assert(out.phase == PHOTO_STRAIGHT);
    out = observe(&st, input(205, 134, 0, 0, 1400),
                  corner(3, 191, 110, 0, PORT_DOWN | PORT_LEFT, 120, 0));
    assert(out.phase == PHOTO_APPROACH && out.mean_mm_s < 2000);
    out = observe(&st, input(207, 136, 0, 0, 600),
                  corner(4, 193, 112, 0, PORT_DOWN | PORT_LEFT, 118, 0));
    assert(out.phase == PHOTO_APPROACH && st.photo.corner_frames == 2);
    out = observe(&st, input(209, 138, 0, 0, 1400),
                  corner(5, 195, 114, 0, PORT_DOWN | PORT_LEFT, 116, 1));
    assert(out.phase == PHOTO_PIVOT && out.reason == PHOTO_REASON_TURN_ENTER);
    assert(out.mean_mm_s > 0 && out.yaw_ref_mdeg_s > 0);
    route_plan_init(&st, left_plan, 2, 0, 0);
    observe(&st, input(20, 0, 0, 0, 950), corner(1, 15, 0, 0, PORT_DOWN|PORT_LEFT, 54, 1));
    out = observe(&st, input(40, 25, 0, 0, 950), corner(2, 36, 20, 0, PORT_DOWN|PORT_LEFT, 34, 1));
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
    out = tick(&st, 316, 605, -160000, 0, 600);
    assert(out.phase == PHOTO_PIVOT);
    out = tick(&st, 318, 610, -160000, 0, 600);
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
    assert(out.exit_confirmations == 0 && out.mean_mm_s <= (int)(1000.f*vm_turn_speed()));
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
    assert(out.phase == PHOTO_RECOVERY && out.exit_confirmations == 0 && out.mean_mm_s <= (int)(1000.f*vm_turn_speed()));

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
    RoutePhotoCommand first_tick = tick(&st, 154, 190, 0, 0, 650);
    int arc_speed = (int)lroundf(1000.f*vm_turn_speed());
    assert(first_tick.phase == PHOTO_PIVOT && first_tick.mean_mm_s == arc_speed);
    assert(first_tick.yaw_ref_mdeg_s > 0);
    RoutePhotoCommand mid_tick = tick(&st, 274, 240, 45000, 350000, 650);
    assert(mid_tick.phase == PHOTO_PIVOT && mid_tick.mean_mm_s == arc_speed);
    assert(mid_tick.yaw_ref_mdeg_s > 200000);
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
    RoutePhotoCommand out = observe(&st, input(15, 5, 0, 0, 650), obs);
    assert(out.phase == PHOTO_STRAIGHT); /* 未检出前向线不足以确认尽头 */
    out = observe(&st, input(35, 105, 0, 0, 650), corner(2, 30, 100, 0, left, 200, 1));
    assert(out.phase == PHOTO_APPROACH);
    out = observe(&st, input(55, 155, 0, 0, 650), corner(3, 50, 150, 0, left, 150, 1));
    assert(out.phase == PHOTO_APPROACH && st.photo.corner_frames == 2);
    obs = corner(4, 70, 157, 0, left, 143, 1);
    obs.junction.clear_ports = 0;
    out = observe(&st, input(75, 159, 0, 0, 650), obs);
    assert(out.phase == PHOTO_APPROACH && st.photo.corner_frames == 2 && !st.executing_turn);
    out = observe(&st, input(95, 176, 0, 0, 0), corner(5, 90, 175, 0, left, 125, 1));
    assert(out.phase == PHOTO_APPROACH && st.photo.corner_frames == 2);
    out = observe(&st, input(115, 192, 0, 0, 0), corner(6, 110, 192, 0, left | PORT_UP, 108, 1));
    assert(out.phase == PHOTO_APPROACH && st.photo.corner_obscured &&
           !st.executing_turn && out.mean_mm_s == 0);
    RoutePlanState repeated = st;
    out = observe(&repeated, input(135,193,0,0,0), corner(7,130,193,0,left | PORT_UP,107,1));
    assert(out.phase == PHOTO_FAULT && out.reason == PHOTO_REASON_TURN_CONFLICT);
    out = observe(&st, input(135, 193, 0, 0, 0), corner(7, 130, 193, 0, left, 107, 1));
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
    out = observe(&st, input(335, 586, 90000, 0, 450), obs);
    assert(out.phase == PHOTO_STRAIGHT && st.photo.corner_frames == 0);

    /* 真实弯在旧岔心之后 90 mm，位置分离且有强端口证据，正常走双帧确认。 */
    obs = corner(5, 350, 593, 90000, left, 107, 0);
    obs.step_idx = 2;
    obs.junction_error_mm = 25;
    out = observe(&st, input(355, 595, 90000, 0, 450), obs);
    assert(out.phase == PHOTO_STRAIGHT && st.photo.corner_frames == 0);
    obs.frame_seq = 6;
    obs.captured_ms = 370;
    obs.capture_odo = mygo_mm_to_counts(602);
    obs.junction_range_mm = 98;
    obs.junction_strong = 1;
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
    RoutePlanState preview;
    route_plan_init(&preview, MYGO_NUMBERED_PHOTO_PLAN, MYGO_NUMBERED_PHOTO_STEP_COUNT,0,0);
    preview.step_idx=1;
    preview.photo.reference_heading_mdeg=90000;
    const int ports=PORT_DOWN|PORT_LEFT|PORT_UP;
    RoutePhotoObservation seen=corner(1,30,100,90000,ports,400,1);
    seen.step_idx=1;
    observe(&preview,input(35,105,90000,0,1050),seen);
    seen=corner(2,50,120,90000,ports,380,1);
    seen.step_idx=1;
    observe(&preview,input(55,125,90000,0,1050),seen);
    assert(preview.photo.corner_frames==2 && !preview.photo.straight_locked);
    RoutePlanState unseen=preview;
    RoutePhotoInput missing=input(300,380,94000,0,1050);
    missing.line_valid=0;
    assert(route_plan_tick_photo(&unseen,&missing).phase!=PHOTO_APPROACH || !unseen.photo.straight_locked);
    assert(tick(&preview,300,380,94000,0,1050).phase==PHOTO_APPROACH && preview.photo.straight_locked);
    assert(tick(&preview,390,475,94000,0,1050).reason==PHOTO_REASON_STRAIGHT_PASSED);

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
    assert(out.mean_mm_s <= PHOTO_FALLBACK_MM_S && out.yaw_ref_mdeg_s < 0 && st.step_idx == 1);
    out = tick(&st, 710, 580, 90000, 0, 0);
    assert(out.phase == PHOTO_FAULT && out.reason == PHOTO_REASON_STRAIGHT_LIMIT && st.step_idx == 1);

    st = locked;
    in = input(220, 580, 66734, 0, 1100);
    in.line_yaw_ref_mdeg_s = 60000;
    out = route_plan_tick_photo(&st, &in);
    assert(out.mean_mm_s > 0 && out.yaw_ref_mdeg_s > 0 && st.step_idx == 2);
    st = locked;
    in.line_yaw_ref_mdeg_s = -60000;
    out = route_plan_tick_photo(&st, &in);
    assert(out.yaw_ref_mdeg_s > 0 && st.step_idx == 1);
    st = locked;
    in.heading_mdeg = 55000;
    in.line_yaw_ref_mdeg_s = 60000;
    out = route_plan_tick_photo(&st, &in);
    assert(out.mean_mm_s == 0 && out.yaw_ref_mdeg_s > 0 && st.step_idx == 1);
    st = locked;
    out = tick(&st, 200, 715, 90000, 0, 450);
    assert(out.phase == PHOTO_FAULT && out.reason == PHOTO_REASON_STRAIGHT_LIMIT && st.step_idx == 1);

    st = locked;
    RoutePhotoObservation obs = corner(3, 75, 529, 90000, PORT_DOWN | PORT_LEFT, 81, 1);
    obs.step_idx = 1;
    obs.junction_error_mm = 25;
    out = observe(&st, input(80, 531, 90000, 0, 450), obs);
    assert(out.phase == PHOTO_FAULT && out.reason == PHOTO_REASON_STRAIGHT_CONFLICT && st.step_idx == 1);
}

/* A recorded left turn after a through-crossing must not fire on the crossing. */
static void test_crossing_requires_explicit_turn(void)
{
    RoutePlanState st;
    const int cross = PORT_DOWN | PORT_LEFT | PORT_UP | PORT_RIGHT;
    RouteStep requested[2] = { left_plan[0], left_plan[1] };
    route_plan_init(&st, requested, 2, 0, 0);
    st.photo.leg_count = 1;
    st.photo.driven_legs[0].y0 = -100.f;
    st.photo.driven_legs[0].y1 = 500.f;
    RoutePlanState initial = st;
    RoutePhotoObservation first = corner(1, 10, 0, 0, cross, 160, 1);
    RoutePhotoObservation next = corner(2, 40, 40, 0, cross, 120, 1);
    observe(&st,input(15,4,0,0,950),first);
    assert(observe(&st,input(45,44,0,0,950),next).phase == PHOTO_STRAIGHT);
    requested[0].expected_ports = cross;
    st = initial;
    observe(&st,input(15,4,0,0,950),first);
    assert(observe(&st,input(45,44,0,0,950),next).phase == PHOTO_PIVOT);
}

static void test_three_far_fields(void)
{
    RoutePlanState st;
    begin_turn(&st,left_plan,0);
    assert(tick(&st,320,290,90000,0,500).phase == PHOTO_RECOVERY);
    RoutePhotoObservation far = {.exit_far=1,.capture_heading_mdeg=90000,.exit_heading_mdeg=90000};
    for (int n=0; n<3; ++n) {
        int travel = 292 + 12*n;
        far.frame_seq = 6+n;
        far.captured_ms = 325+20*n;
        far.capture_odo = mygo_mm_to_counts(travel);
        RoutePhotoInput in = input(far.captured_ms+8,travel+3,90000,0,600);
        in.exit_progress_valid = 1;
        in.exit_progress_mm = 90;
        RoutePhotoCommand out = observe(&st,in,far);
        assert(out.phase == (n == 2 ? PHOTO_TERMINAL : PHOTO_RECOVERY));
    }
}

int main(void)
{
    test_crossing_requires_explicit_turn();
    test_three_far_fields();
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
