/**
 * @file test_photo_route.c
 * @brief 照片路线规划器单元测试：验证候选路口制动、镜像双帧收角、出弯双帧确认与末段投影停车。
 */
#include "../control/camera_geom.h"
#include "../control/route_plan.h"
#include <assert.h>
#include <stdio.h>

static const RouteStep left_plan[] = {
    {ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, 0, 0, 0, 90000, 0},
    {ROUTE_STOP, 0, SEG_NONE, 400, 0, 0, 90000, 0}
};
static const RouteStep right_plan[] = {
    {ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 0, 0, 0, 270000, 0},
    {ROUTE_STOP, 0, SEG_NONE, 400, 0, 0, 270000, 0}
};

static RoutePhotoInput input(uint32_t now, int distance_mm, int heading, int yaw, int speed)
{
    return (RoutePhotoInput){
        .now_ms = now, .odo = mygo_mm_to_counts(distance_mm),
        .heading_mdeg = heading, .yaw_mdeg_s = yaw, .yaw_valid = 1,
        .speed_mm_s = speed, .cruise_mm_s = 2800, .observe_limit_mm_s = 2000
    };
}

static RoutePhotoObservation corner(uint32_t seq, uint32_t captured_ms, int distance_mm,
                                    int heading, int ports, int range_mm, int strong)
{
    return (RoutePhotoObservation){
        .frame_seq = seq, .captured_ms = captured_ms, .uncertainty_ms = 5,
        .capture_odo = mygo_mm_to_counts(distance_mm), .capture_heading_mdeg = heading,
        .junction = {.detected = 1, .ports = ports}, .junction_range_mm = range_mm,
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
    out = tick(st, 145, 180, heading, 0, 600);
    assert(out.phase == PHOTO_APPROACH && st->photo.corner_frames == 1);
    assert(out.mean_mm_s == 0); /* 实时证据过期后仅保留制动停住，待新鲜确认后再起转 */
    out = observe(st, input(150, 180, heading, 0, 600), second);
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
    assert(out.phase == PHOTO_APPROACH && out.reason == PHOTO_REASON_BRAKING_WINDOW);
    assert(out.mean_mm_s == 0 && out.yaw_ref_mdeg_s == 0);
    out = tick(&st, 215, 192, 0, 0, 950);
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
    out = tick(&st, 316, 500, -160000, 0, 600);
    assert(out.phase == PHOTO_PIVOT);
    out = tick(&st, 318, 502, -160000, 0, 600);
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
    assert(out.exit_confirmations == 0 && out.mean_mm_s < 530);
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
    assert(out.phase == PHOTO_RECOVERY && out.exit_confirmations == 0 && out.mean_mm_s <= 450);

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
}

static void test_terminal_overrun_and_counter_wrap(void)
{
    RoutePlanState st;
    route_plan_init(&st, &left_plan[1], 1, mygo_mm_to_counts(120), 0);
    RoutePhotoCommand out = tick(&st, 200, 605, 0, 0, 400);
    assert(out.phase == PHOTO_FAULT && out.reason == PHOTO_REASON_STOP_LIMIT && !st.finished);
    assert(MYGO_NUMBERED_PHOTO_PLAN[22].dist_mm == 2556);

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
    /* 首拍（elapsed = 0 ms）：受入弯斜坡软启动限幅，偏航速率参考不得直接打满 470°/s */
    RoutePhotoCommand first_tick = tick(&st, 154, 190, 0, 0, 650);
    assert(first_tick.phase == PHOTO_PIVOT);
    assert(first_tick.yaw_ref_mdeg_s > 0 && first_tick.yaw_ref_mdeg_s <= 190000);
    assert(first_tick.mean_mm_s == 650);

    /* 弯中过半（elapsed = 120 ms, 已转 45°, remaining = 45°）：偏航斜坡已完全放开 */
    RoutePhotoCommand mid_tick = tick(&st, 274, 240, 45000, 350000, 650);
    assert(mid_tick.phase == PHOTO_PIVOT);
    assert(mid_tick.yaw_ref_mdeg_s > 200000);
    assert(mid_tick.mean_mm_s == 650);

    /* 弯末收口（remaining = 10°）：均速平滑降向恢复速度 450 mm/s 且偏航请求柔和收敛 */
    RoutePhotoCommand late_tick = tick(&st, 350, 275, 80000, 150000, 560);
    assert(late_tick.phase == PHOTO_PIVOT);
    assert(late_tick.mean_mm_s > 450 && late_tick.mean_mm_s < 600);
    assert(late_tick.yaw_ref_mdeg_s < 40000);

    /* 到位且角速率衰减至稳态门槛内后无过冲切入 PHOTO_RECOVERY */
    RoutePhotoCommand settle_tick = tick(&st, 390, 290, 88500, 25000, 460);
    assert(settle_tick.phase == PHOTO_RECOVERY && settle_tick.reason == PHOTO_REASON_TURN_SETTLED);
}

int main(void)
{
    test_braking_and_wrong_corner();
    test_turn_budget_and_mirrored_settle();
    test_exit_and_terminal();
    test_exit_qualification_and_travel_limit();
    test_slow_exit_pair_with_pivot_preview();
    test_terminal_overrun_and_counter_wrap();
    test_weak_candidate_anti_hijack();
    test_elegant_pivot_profile();
    puts("photo route regression passed");
    return 0;
}
