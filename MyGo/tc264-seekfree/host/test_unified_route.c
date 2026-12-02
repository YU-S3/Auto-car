/**
 * @file test_unified_route.c
 * @brief Unit and closed-loop kinematic verification for MyGo's unified stack:
 *        StraightTD, ChassisAllocator, PoseHistory, SegmentRoute, CornerController,
 *        cold-start length learning, CRC32 Flash pack/unpack, and hot-start Euler arcs.
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "../control/chassis_allocator.h"
#include "../control/pose_history.h"
#include "../control/segment_route.h"
#include "../control/corner_controller.h"
#include "../control/camera_geom.h"

static int find_cy_for_range_mm(int range_mm)
{
    int best_cy = 60, best_err = 9999;
    for (int cy = 10; cy <= 115; ++cy) {
        int err = abs(vision_ground_range_mm(cy) - range_mm);
        if (err < best_err) {
            best_err = err;
            best_cy = cy;
        }
    }
    return best_cy;
}

static void test_td_allocator_and_pose(void)
{
    /* 1. StraightTD deadband + critical damping response. */
    StraightTD td = {0};
    straight_td_update(&td, 2.0f, 15.f, 1.f, 0.002f);
    assert(straight_td_deadband_error(&td, 3.0f) == 0.f);
    for (int i = 0; i < 40; ++i) straight_td_update(&td, 10.0f, 15.f, 1.f, 0.002f);
    assert(td.v1 > 9.0f && td.v1 <= 10.5f);
    assert(straight_td_deadband_error(&td, 3.0f) > 6.0f);

    /* 2. ChassisAllocator yaw-priority under budget & reverse-error integral leak. */
    ChassisAllocator alloc = {0.8f, 0.f, 0.f};
    ChassisTarget tgt = {
        .target_rps = 10.f, .accel_rps2 = 0.f, .yaw_goal = 6.f,
        .yaw_slope = 0.f, .turn_mix = 1.f, .breakaway_left = 90, .breakaway_right = 150
    };
    int d_hi[2], d_lo[2];
    ChassisAllocator a_hi = alloc, a_lo = alloc;
    chassis_allocate(&a_hi, &tgt, 20.f, 0, 780, 1500, 2, d_hi);
    chassis_allocate(&a_lo, &tgt, 20.f, 0, 780, 400, 2, d_lo);
    assert(d_lo[0] + d_lo[1] <= 400);
    assert(abs((d_lo[1] - d_lo[0]) - (d_hi[1] - d_hi[0])) <= 2);
    /* Reverse large error (target 10 - mean 20 = -10) leaks stale positive integral. */
    assert(a_hi.speed_integral < 0.8f * 0.95f);

    /* 3. PoseHistory +/-180 deg wrap-around interpolation. */
    PoseHistory ph;
    pose_history_reset(&ph);
    pose_history_record(&ph, 100u, 1000, 178000, 72.f / RIGHT_COUNTS_PER_REV);
    pose_history_record(&ph, 110u, 1200, -178000, 72.f / RIGHT_COUNTS_PER_REV);
    PoseSample interp;
    assert(pose_history_at(&ph, 105u, 5u, &interp));
    assert(interp.odo == 1100);
    assert(abs(pose_wrap_mdeg(interp.heading_mdeg - 180000)) <= 500);
}

static void test_segment_route_geometry_and_pack(void)
{
    /* 1. Analytical Euler 90-deg spiral integral check (left and right). */
    RouteSegment left_seg = {ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, SEG_DIST_LEARNED, 800, 60, 190, 1120, 90000};
    RouteSegment right_seg = {ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, SEG_DIST_LEARNED, 800, 60, 190, 1120, 0};
    float arc_len = 0.f, kappa = 0.f, h_off = 0.f;
    segment_route_eval_arc(&left_seg, 0.f, &arc_len, &kappa, &h_off);
    assert(fabsf(arc_len - 190.f * 1.63816835f) < 0.2f);
    assert(fabsf(kappa) < 1e-4f && fabsf(h_off) < 1e-4f);

    double angle_int = 0.0;
    const int steps = 1000;
    const float ds = arc_len / (float)steps;
    for (int i = 0; i < steps; ++i) {
        segment_route_eval_arc(&left_seg, ((float)i + 0.5f) * ds, &arc_len, &kappa, &h_off);
        angle_int += (double)kappa * (0.001 * (double)ds);
    }
    assert(fabs(angle_int - 1.57079633) < 0.005);
    segment_route_eval_arc(&right_seg, arc_len, &arc_len, &kappa, &h_off);
    assert(fabsf(h_off + 1.57079633f) < 0.005f);

    /* 2. Onboard radius trimming + two-pass speed sweep. */
    static const RouteSegment short_tpl[4] = {
        {ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, SEG_DIST_LEARNED, 1000, 60, 190, 1120,  90000},
        {ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, SEG_DIST_LEARNED,  240, 60, 190, 1120,      0},
        {ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, SEG_DIST_LEARNED,  900, 60, 190, 1120,  90000},
        {ROUTE_STOP,  0,                      SEG_NONE, SEG_DIST_SURVEYED, 600, 60,   0,   80,  90000},
    };
    SegmentRoute r;
    segment_route_init(&r, short_tpl, 4, 1, 1000);
    segment_route_plan_speeds(&r, 8.f, 3.f, 4.f, 2.8f);
    /* Short 240 mm middle leg auto-trims neighboring tangent radii <= 0.48 * 240 = 115 mm. */
    assert(r.segments[0].turn_radius_mm <= 116 && r.segments[1].turn_radius_mm <= 116);
    assert(r.entry_speed_mm_s[3] <= r.segments[2].corner_speed_mm_s + 50);

    /* 3. Pack / unpack CRC32 verification and tamper rejection. */
    SegmentRoutePack pack;
    uint32_t bytes = segment_route_pack(&r, &pack);
    assert(bytes == sizeof(SegmentRoutePack));
    SegmentRoute unpacked;
    assert(segment_route_unpack(&unpacked, &pack, short_tpl, 4, 800));
    assert(unpacked.loaded_from_flash == 1 && unpacked.speed_scale_permille == 800);
    assert(unpacked.segments[0].length_mm == 1000 && unpacked.segments[1].length_mm == 240);

    pack.segments[1].length_mm += 5;
    assert(!segment_route_unpack(&unpacked, &pack, short_tpl, 4, 800));
}

/* Simulate a 4-corner rectangular closed route: cold explore run -> pack/unpack -> hot Euler-arc run. */
static float simulate_lap(SegmentRoute *route, float leg_mm[4], int stop_mm)
{
    CornerController ctrl;
    PoseHistory poses;
    pose_history_reset(&poses);
    corner_controller_init(&ctrl, 0, 0, 0u);

    uint32_t now_ms = 0u, frame_seq = 1u, last_cam_ms = 0u;
    float s_mm = 0.f, speed_mps = 0.f;
    int heading_mdeg = 0;
    const int dt_ms = 2;
    const float counts_per_mm = (float)RIGHT_COUNTS_PER_REV / 72.f;
    float corner_s[4] = {leg_mm[0], leg_mm[0] + leg_mm[1],
                         leg_mm[0] + leg_mm[1] + leg_mm[2],
                         leg_mm[0] + leg_mm[1] + leg_mm[2] + leg_mm[3]};
    float finish_s = corner_s[3] + (float)stop_mm;

    for (int tick = 0; tick < 30000; ++tick) {
        now_ms += (uint32_t)dt_ms;
        int odo = (int)lroundf(s_mm * counts_per_mm);
        pose_history_record(&poses, now_ms, odo, heading_mdeg, 72.f / RIGHT_COUNTS_PER_REV);

        int idx = route->active_idx;
        float dist_to_apex = idx < 4 ? (corner_s[idx] - s_mm) : (finish_s - s_mm);

        /* Synthetic camera delivery every 20 ms. */
        if (now_ms - last_cam_ms >= 20u) {
            last_cam_ms = now_ms;
            frame_seq++;
            if (idx < 4 && (ctrl.phase == UNIFIED_STRAIGHT || ctrl.phase == UNIFIED_APPROACH) &&
                dist_to_apex >= 60.f && dist_to_apex <= 450.f) {
                int cy = find_cy_for_range_mm((int)dist_to_apex);
                UnifiedJunctionObs jobs = {
                    .junction = {.detected = 1, .cx = STRAIGHT_CENTRE_X, .cy = cy,
                                 .ports = route->segments[idx].expected_ports,
                                 .arm_left = 20, .confidence = 85},
                    .frame_seq = frame_seq,
                    .observed_ms = now_ms - 4u,
                    .uncertainty_ms = 2u,
                    .step_idx = idx,
                    .capture_odo = odo - (int)lroundf(speed_mps * 4.f * counts_per_mm),
                    .capture_heading_mdeg = heading_mdeg,
                    .capture_x_mm = poses.x_mm,
                    .capture_y_mm = poses.y_mm,
                    .junction_range_mm = vision_ground_range_mm(cy),
                    .junction_strong = cy >= PHOTO_CONFIRM_ROW,
                };
                corner_controller_submit_junction(&ctrl, &jobs);
            }
        }

        RouteView view = {.valid = 1, .near_x = STRAIGHT_CENTRE_X, .far_x = STRAIGHT_CENTRE_X,
                          .elbow_y = -1, .side_y = -1, .diode_y = -1, .threshold = 150, .support = 55};
        int mrps = (int)(1000.f * speed_mps / (COURSE_WHEEL_DIAMETER_M * 3.14159265f));
        UnifiedControlInput in = {
            .now_ms = now_ms, .dt_ms = dt_ms, .odo = odo,
            .heading_mdeg = heading_mdeg,
            .yaw_cdps = (int)(ctrl.prev_yaw_goal * 5729.58f),
            .yaw_valid = 1, .wheel_mrps = {mrps, mrps}, .cv = 810,
            .view = view, .fresh_line = 1, .view_ms = now_ms, .fresh_view_ms = now_ms,
            .gap_ms = 20u, .uncertainty_ms = 2u,
            .cruise_mps = 2.8f, .max_wheel_rps = 48.f, .accel_mps2 = 3.5f, .brake_mps2 = 4.5f,
            .poses = &poses
        };
        UnifiedControlOutput out = corner_controller_tick(&ctrl, route, &in);
        if (out.search_bend && (now_ms % 20u) == 0u) {
            UnifiedExitObs eobs = {
                .stripe = {.near_x = STRAIGHT_CENTRE_X, .far_x = STRAIGHT_CENTRE_X,
                           .far_support = 20, .near_support = 14},
                .frame_seq = frame_seq + 1000u,
                .observed_ms = now_ms - 4u,
                .uncertainty_ms = 2u,
                .bend_id = out.search_bend,
                .capture_heading_mdeg = heading_mdeg,
                .capture_x_mm = poses.x_mm,
                .capture_y_mm = poses.y_mm,
            };
            corner_controller_submit_exit(&ctrl, &eobs);
        }

        assert(out.phase != UNIFIED_FAULT);
        if (out.phase == UNIFIED_PARKED) {
            return 0.001f * (float)now_ms;
        }
        /* First-order kinematic response matching chassis dynamics. */
        float target_mps = out.chassis.target_rps * (COURSE_WHEEL_DIAMETER_M * 3.14159265f);
        speed_mps += (target_mps - speed_mps) * (0.001f * (float)dt_ms) / 0.030f;
        s_mm += speed_mps * (float)dt_ms;
        heading_mdeg = pose_wrap_mdeg(heading_mdeg + pose_mdeg(out.chassis.yaw_goal * 0.001f * (float)dt_ms));
    }
    assert(0 && "Simulation exceeded max ticks");
    return -1.f;
}

static void test_cold_learn_then_hot_arc_lap(void)
{
    static const RouteSegment square_tpl[5] = {
        {ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, SEG_DIST_SURVEYED, 1100, SEGMENT_WINDOW_LEARNED_MM, 190, 1120,  90000},
        {ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, SEG_DIST_SURVEYED,  950, SEGMENT_WINDOW_LEARNED_MM, 190, 1120, 180000},
        {ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, SEG_DIST_SURVEYED, 1200, SEGMENT_WINDOW_LEARNED_MM, 190, 1120, 270000},
        {ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, SEG_DIST_SURVEYED,  850, SEGMENT_WINDOW_LEARNED_MM, 190, 1120,      0},
        {ROUTE_STOP, 0,                     SEG_NONE, SEG_DIST_SURVEYED,  700, SEGMENT_WINDOW_LEARNED_MM,   0,   80,      0},
    };
    float legs[4] = {1100.f, 950.f, 1200.f, 850.f};

    /* 1. Cold-start explore lap (unknown lengths). */
    SegmentRoute cold;
    segment_route_init(&cold, square_tpl, 5, 0, 1000);
    assert(!segment_route_all_known(&cold));
    segment_route_plan_speeds(&cold, 8.f, 3.5f, 4.5f, 2.8f);
    float cold_time_s = simulate_lap(&cold, legs, 700);
    assert(segment_route_all_known(&cold));
    assert(cold.map_dirty == 1u);
    for (int i = 0; i < 4; ++i) {
        assert(cold.segments[i].dist_source == SEG_DIST_LEARNED);
        assert(abs(cold.segments[i].length_mm - (int)legs[i]) <= 35);
    }

    /* 2. Persist via CRC32 pack -> hot-start lap at 100% scale. */
    SegmentRoutePack pack;
    assert(segment_route_pack(&cold, &pack) == sizeof(pack));
    SegmentRoute hot;
    assert(segment_route_unpack(&hot, &pack, square_tpl, 5, 1000));
    segment_route_plan_speeds(&hot, 8.f, 3.5f, 4.5f, 2.8f);
    float hot_time_s = simulate_lap(&hot, legs, 700);
    assert(hot_time_s > 0.f && hot_time_s < cold_time_s);
}

int main(void)
{
    test_td_allocator_and_pose();
    test_segment_route_geometry_and_pack();
    test_cold_learn_then_hot_arc_lap();
    puts("PASS: unified TD, yaw-priority allocator, pose history, Euler arcs, onboard speed sweep, cold learn and hot race");
    return 0;
}
