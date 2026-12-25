/* Diagnostic only. The conflicting frame at 13810 ms was overwritten.
 * Try alternative observations at the same ground location with the flashed planner. */
#include <assert.h>
#include <stdio.h>
#include "route_plan.h"
#include "vehicle_model.h"

static void compare(const char *label, int ports, int clear, enum RoutePhotoPhase expected_phase)
{
    RoutePlanState st;
    route_plan_init(&st, MYGO_NUMBERED_PHOTO_PLAN, MYGO_NUMBERED_PHOTO_STEP_COUNT, 0, 0);
    st.step_idx = 2;
    st.step_start_odo = 185327;
    RoutePhotoState *p = &st.photo;
    p->phase = PHOTO_APPROACH;
    p->phase_start_ms = 13751;
    p->phase_start_odo = p->corner_capture_odo = 272178;
    p->corner_capture_ms = 13751;
    p->corner_frame_seq = 884;
    p->corner_odo = 283520;
    p->corner_error_mm = 25;
    p->corner_uncertainty_ms = 8;
    p->reference_heading_mdeg = 90000;
    p->passed_straight = 1;
    p->passed_straight_odo = 187154;
    p->passed_straight_error_mm = 25;
    /* Hypothesis: start with even a strong two-field match and perfect heading. */
    p->corner_frames = 2;
    p->corner_strong = 1;
    RoutePhotoInput in = {.now_ms=13810, .odo=275749, .heading_mdeg=90000,
        .yaw_valid=1, .line_valid=1, .speed_mm_s=1000, .cruise_mm_s=1342, .observe_limit_mm_s=1342};
    RoutePhotoObservation obs = {.frame_seq=885, .captured_ms=13800, .uncertainty_ms=8,
        .step_idx=2, .capture_odo=in.odo, .capture_heading_mdeg=in.heading_mdeg,
        .junction={.detected=1,.ports=ports,.clear_ports=clear}, .junction_strong=1,
        .junction_range_mm=vm_travel_mm(p->corner_odo,in.odo), .junction_error_mm=25};
    route_plan_submit_photo(&st, &obs);
    RoutePhotoCommand out = route_plan_tick_photo(&st, &in);
    printf("%s ports=%d clear=%d range_mm=%d phase=%d reason=%d count=%d obscured=%d forward_mm_s=%d\n",
        label, ports, clear, obs.junction_range_mm, out.phase, out.reason, p->corner_frames,
        p->corner_obscured, out.mean_mm_s);
    assert(out.phase == expected_phase);
    if (out.phase == PHOTO_STRAIGHT)
        assert(out.reason == PHOTO_REASON_CANDIDATE_LOST && p->corner_obscured && !p->corner_frames);
}

int main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    compare("left and forward clear",PORT_DOWN|PORT_LEFT,PORT_UP,PHOTO_PIVOT);
    compare("partial, forward unknown",PORT_DOWN|PORT_LEFT,0,PHOTO_PIVOT);
    compare("forward reported",PORT_DOWN|PORT_LEFT|PORT_UP,0,PHOTO_STRAIGHT);
    compare("left reported clear",PORT_DOWN,PORT_LEFT,PHOTO_STRAIGHT);
    return 0;
}
