#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "../control/numbered_course.c"

static int turning_edge(int completed) {
    for (int i = 0; i < LAST; ++i) {
        if (path[i].turning && path[i].completed == completed) return i;
    }
    assert(0);
    return 0;
}

static void test_yaw_settling(int completed, int direction) {
    CourseFollower course = {.edge = turning_edge(completed)};
    RouteControl route = {.heading_mdeg = 1000};
    begin_bend(&course, &route);
    assert(course.bend_id == completed + 1 && route.turn_dir == direction);
    const Knot *exit = &path[course.bend_exit];
    const float heading = .001f * exit->heading_mrad;
    course.edge = course.bend_exit;
    upcoming_bend(&course);

    /* At geometric exit: gentle remaining angle allows smooth completion,
     * high residual yaw rate or overshoot triggers active counter-damping. */
    float slow = direction * settle_yaw(&course, exit->station_mm,
                                        heading + direction * .10f + 2.f * 3.14159265f,
                                        direction * .2f, direction * 2.f, .002f);
    float fast = direction * settle_yaw(&course, exit->station_mm, heading + direction * .10f,
                                        direction * 6.f, direction * 2.f, .002f);
    float over = direction * settle_yaw(&course, exit->station_mm, heading - direction * .10f,
                                        0.f, direction * 2.f, .002f);
    assert(slow > .5f && fast < 0.f && over < 0.f);
    assert(fabsf(course.turn_mix) <= 3.f * .002f / COURSE_TURN_MIX_S + 1e-6f);

    /* Once settled past the geometric exit, lateral centering omega is preserved. */
    float centered = settle_yaw(&course, exit->station_mm + 40.f, heading,
                                0.f, direction * 1.1f, .002f);
    assert(fabsf(centered - direction * 1.1f) < 1e-5f);
}

static void test_adjacent_bends_and_blending(void) {
    /* Opposite-direction close bends (14 -> 15) and same-direction (5 -> 6). */
    CourseFollower course = {.edge = turning_edge(13), .turn_mix = .7f};
    RouteControl route = {.heading_mdeg = 180000, .phase = PIVOT};
    begin_bend(&course, &route);
    course.exit_frames = 2;
    course.exit_good_bend = course.bend_id;
    course.exit_released = 1;
    int first_id = course.bend_id;
    int first_exit = course.bend_exit;

    course.edge = turning_edge(14);
    route.heading_mdeg = 90000;
    begin_bend(&course, &route);
    assert(course.bend_id == first_id + 1 && course.bend_entry > first_exit);
    assert(route.turn_dir == path[course.edge].turning);
    assert(route.pivot_start_mdeg == route.heading_mdeg);
    assert(course.exit_frames == 0 && course.exit_good_bend == 0 && course.exit_released == 0);

    /* Smooth PWM blending across small turn_mix increments. */
    course.target_rps = course.mean_rps = 22.f;
    int before[2], after[2];
    course_allocate(&course, 0, 810, 1500, 2, before);
    course.turn_mix += .002f / COURSE_TURN_MIX_S;
    course_allocate(&course, 0, 810, 1500, 2, after);
    for (int i = 0; i < 2; ++i) {
        assert(before[i] >= 0 && before[i] <= 750);
        assert(abs(after[i] - before[i]) <= 4);
    }
}

static void test_exit_vision_and_85ms_cadence(void) {
    CourseFollower f = {.edge = turning_edge(0)};
    RouteControl r = {.heading_mdeg = 90000};
    begin_bend(&f, &r);
    const Knot *exit = &path[f.bend_exit];
    f.x = .001f * exit->x_mm;
    f.y = .001f * exit->y_mm;
    f.edge = f.bend_exit;
    upcoming_bend(&f);
    f.exit_heading_error = 0.f;

    /* Early bend must not arm exit search. */
    (void)exit_steer(&f, path[f.bend_entry].station_mm + 5.f, 1.2f, 0.f, 1000u, .002f);
    assert(f.search_bend == 0);

    /* At exit: aligned far-only frame unlocks stage 1 only (not stage 2 / released). */
    int expected_heading_mdeg = (int)lroundf((3.14159265f - .001f * exit->heading_mrad) * 180000.f / 3.14159265f);
    f.exit_observation = (CourseExitObservation){
        .stripe = {STRAIGHT_CENTRE_X, STRAIGHT_CENTRE_X, 20, 0},
        .frame = 10u,
        .completed_ms = 1000u,
        .bend_id = f.bend_id,
        .heading_mdeg = expected_heading_mdeg
    };
    (void)exit_steer(&f, exit->station_mm + 20.f, 1.5f, 0.2f, 1015u, .002f);
    assert(f.search_bend == f.bend_id && f.exit_frames == 1u && !f.exit_near_measured);

    /* Simulate 85 ms camera cadence at 1.5 m/s: at t=1075 ms (age=75 ms, 1.5*0.075=0.1125m > 0.10m)
     * active frame expires, yet confirmation history survives for the second real frame at 1085 ms. */
    (void)exit_steer(&f, exit->station_mm + 80.f, 1.5f, 0.2f, 1075u, .002f);
    assert(f.exit_frames == 0u && f.exit_good_bend == f.bend_id);

    /* Duplicate frame sequence must not confirm. */
    f.exit_observation.completed_ms = 1085u;
    (void)exit_steer(&f, exit->station_mm + 95.f, 1.5f, 0.2f, 1095u, .002f);
    assert(f.exit_frames == 0u);

    /* Cross-bend frame must be rejected. */
    f.exit_observation.frame = 11u;
    f.exit_observation.bend_id = f.bend_id + 1;
    (void)exit_steer(&f, exit->station_mm + 100.f, 1.5f, 0.2f, 1095u, .002f);
    assert(f.exit_frames == 0u);

    /* Second independent real frame at 85 ms gap with near+far measured confirms stage 2. */
    f.exit_observation = (CourseExitObservation){
        .stripe = {STRAIGHT_CENTRE_X, STRAIGHT_CENTRE_X, 22, 16},
        .frame = 12u,
        .completed_ms = 1085u,
        .bend_id = f.bend_id,
        .heading_mdeg = expected_heading_mdeg
    };
    (void)exit_steer(&f, exit->station_mm + 110.f, 1.5f, 0.2f, 1100u, .002f);
    assert(f.exit_frames == 2u && f.exit_near_measured == 1);

    /* Large innovation (wrong bar / lamp slant) immediately drops confirmation. */
    f.exit_observation = (CourseExitObservation){
        .stripe = {STRAIGHT_CENTRE_X + 25, STRAIGHT_CENTRE_X - 25, 20, 14},
        .frame = 13u,
        .completed_ms = 1140u,
        .bend_id = f.bend_id,
        .heading_mdeg = expected_heading_mdeg
    };
    (void)exit_steer(&f, exit->station_mm + 130.f, 1.5f, 0.2f, 1150u, .002f);
    assert(f.exit_frames == 0u && f.exit_good_bend == 0);
}

static void test_staged_speed_short_leg_and_budget_allocator(void) {
    /* Staged recovery & safe cap past 300 mm when near lamp prevents exit_near_measured. */
    CourseFollower f = {.edge = turning_edge(0)};
    RouteControl r = {.heading_mdeg = 90000};
    begin_bend(&f, &r);
    const Knot *exit = &path[f.bend_exit];
    f.edge = f.bend_exit;
    upcoming_bend(&f);
    float recovery = scaled_speed(.001f * exit->speed_mm_s);
    f.speed_command = recovery;
    f.exit_heading_error = 0.f;
    RouteView clean_v = {1, STRAIGHT_CENTRE_X, STRAIGHT_CENTRE_X, -1, -1, -1, 140, 50};
    RouteView lamp_v = {COMPONENT_STEM, STRAIGHT_CENTRE_X, STRAIGHT_CENTRE_X, -1, -1, -1, 140, 20};

    /* Stage 0: high yaw rate caps speed to recovery_speed. */
    f.exit_frames = 1;
    float v0 = exit_speed(&f, exit->station_mm + 40.f, 3.0f, 3.0f, lamp_v, 1, .010f);
    assert(f.exit_speed_stage == 0 && v0 <= recovery + 1e-4f);

    /* Stage 1: steady + far-only allows gentle early acceleration, capped at 1.25 * recovery. */
    f.exit_frames = 1;
    f.exit_near_measured = 0;
    float v1 = exit_speed(&f, exit->station_mm + 60.f, 3.0f, 0.2f, lamp_v, 1, .020f);
    assert(f.exit_speed_stage == 1 && v1 > recovery && v1 <= 1.25f * recovery + 1e-4f);

    /* Past 300 mm over a near lamp (not clean straight): stays safely capped, no crash. */
    f.exit_frames = 0;
    f.exit_released = 0;
    float v_lamp = exit_speed(&f, exit->station_mm + 340.f, 3.0f, 0.2f, lamp_v, 1, .010f);
    assert(!f.exit_released && v_lamp <= recovery + 1e-4f);

    /* Once clean straight returns past 300 mm, exit releases smoothly. */
    float v_clean = exit_speed(&f, exit->station_mm + 360.f, 3.0f, 0.2f, clean_v, 1, .010f);
    assert(f.exit_released == 1 && v_clean > recovery);

    /* Short leg (bend 14 -> bend 15): next-bend braking envelope caps speed below 3.0 m/s. */
    CourseFollower short_f = {.edge = turning_edge(13)};
    RouteControl short_r = {.heading_mdeg = 90000};
    begin_bend(&short_f, &short_r);
    short_f.edge = short_f.bend_exit;
    upcoming_bend(&short_f);
    short_f.exit_heading_error = 0.f;
    short_f.exit_frames = 2;
    short_f.exit_near_measured = 1;
    short_f.speed_command = 2.8f;
    float station_mm = path[short_f.bend_exit].station_mm + 10.f;
    float short_limit = approach_speed_limit(&short_f, station_mm, 2.0f, 3.0f);
    float v_short = exit_speed(&short_f, station_mm, short_limit, 0.1f, clean_v, 1, .010f);
    assert(v_short < 1.8f);

    /* Yaw-priority battery budget allocation & anti-windup: compare abundant vs tight budget. */
    CourseFollower alloc_hi = {0};
    alloc_hi.turn_mix = 1.f;
    alloc_hi.target_rps = 35.f;
    alloc_hi.mean_rps = 15.f;
    alloc_hi.yaw_goal = 8.f;
    alloc_hi.speed_integral = 0.5f;
    CourseFollower alloc_lo = alloc_hi;
    int duty_hi[2], duty_lo[2];
    course_allocate(&alloc_hi, 0, 740, 1500, 2, duty_hi);
    course_allocate(&alloc_lo, 0, 740, 420, 2, duty_lo);
    int diff_hi = duty_hi[1] - duty_hi[0];
    int diff_lo = duty_lo[1] - duty_lo[0];
    assert(duty_hi[0] + duty_hi[1] > 420 && diff_hi > 100);
    assert(duty_lo[0] >= 0 && duty_lo[0] <= 750 && duty_lo[1] >= 0 && duty_lo[1] <= 750);
    assert(duty_lo[0] + duty_lo[1] <= 420);
    /* Differential is preserved under tight battery budget; common mode absorbs the cut. */
    assert(abs(diff_lo - diff_hi) <= 2);
    /* Mean duty was clamped by battery budget -> positive error must not wind up integral. */
    assert(alloc_lo.speed_integral <= 0.5f + 1e-6f);
}

/* A released first exit must still slow the car before the second bend. */
static void test_first_to_second_bend_braking(void) {
    CourseFollower f = {.edge = turning_edge(0), .initialized = 1};
    RouteControl r = {.heading_mdeg = 90000};
    begin_bend(&f, &r);
    f.exit_released = 1;
    f.speed_command = 3.223f;
    f.previous_heading = 3.14159265f / 2.f;
    const int next = turning_edge(1);
    const RouteView line = {1, STRAIGHT_CENTRE_X, STRAIGHT_CENTRE_X, -1, -1, -1, 140, 50};
    const int delta[2] = {0, 0};
    const int wheels[2] = {39000, 39000};
    int goal[2];

    int first_braking = f.bend_exit;
    while (path[first_braking].station_mm < 2400) ++first_braking;
    int late_braking = first_braking;
    while (path[late_braking].station_mm < 3000) ++late_braking;
    const int stations[] = {first_braking, late_braking, next - 1};
    float previous_target = f.speed_command;
    for (unsigned i = 0; i < sizeof(stations) / sizeof(stations[0]); ++i) {
        f.edge = stations[i];
        f.x = .001f * path[f.edge].x_mm;
        f.y = .001f * path[f.edge].y_mm;
        f.vy = 3.223f;
        course_control(&f, &r, line, delta, wheels, 0, 100 + i * 2, 2, 1, 1, 1, goal);
        assert(r.phase == (i == 0 ? STRAIGHT : APPROACH));
        assert(f.exit_released && f.next_bend == next && r.corners == 1);
        assert(f.speed_command < previous_target);
        /* The speed table can flatten at the bend entry. Require braking
         * feedforward along the two approach samples before that plateau. */
        if (i < 2) assert(f.accel_rps2 < 0.f);
        previous_target = f.speed_command;
    }
    assert(previous_target <= scaled_speed(.001f * path[next].speed_mm_s) + .01f);

    f.edge = next;
    f.x = .001f * path[next].x_mm;
    f.y = .001f * path[next].y_mm;
    course_control(&f, &r, line, delta, wheels, 0, 106, 2, 1, 1, 1, goal);
    assert(r.phase == PIVOT && f.bend_id == 2 && !f.exit_released);
}

int main(void) {
    test_yaw_settling(0, 1);
    test_yaw_settling(3, -1);
    test_adjacent_bends_and_blending();
    test_exit_vision_and_85ms_cadence();
    test_staged_speed_short_leg_and_budget_allocator();
    test_first_to_second_bend_braking();
    puts("PASS: signed yaw prediction, settled centering, 85 ms far-to-near exit, staged recovery, short-leg brake, first-to-second braking and yaw-priority budget");
    return 0;
}
