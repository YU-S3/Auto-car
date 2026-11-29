#include "vehicle_app.h"

#include "../board/board.h"
#include "../control/icon_log.h"
#include "../control/outer_lap.h"
#include "../control/outer_lap_params.h"
#include "../control/vision.h"
#include "../control/vision_features.h"
#include "../control/wheel_speed.h"

enum {
    VISION_INTERVAL_MS = 55, CAMERA_WAIT_MS = 100,
    IMU_MAX_AGE_MS = 220, VIEW_MAX_AGE_MS = 450, LOST_LINE_COAST_MS = 180,
    FAN_RUN_PERMILLE = 350, FAN_LEAD_MS = 450,
    MIN_BATTERY_CV = 720, MAX_BATTERY_CV = 1260,
    TRACE_CAPACITY = 64
};

_Static_assert((int)BOARD_FRAME_WIDTH == (int)WIDTH &&
               (int)BOARD_FRAME_HEIGHT == (int)HEIGHT, "Camera grid mismatch");

typedef struct {
    RouteControl route;
    RouteView view;
    WheelLoop wheel[2];
    int count[2];
    int duty[2];
    int target[2];
    int gravity_mg[3];
    int bias_samples, quiet_samples, bias_sum, bias, yaw_cdps, filtered_yaw;
    int fan_ramp_ms, fan_duty;
    int settle_ms;
    unsigned guide_cut;
    UpperHistory upper;
    IconLog icon_log;
    uint32_t last_tick, next_tick, last_decision, imu_ms, fresh_view_ms, frame_sequence, frames;
    uint32_t guide_tick, gap_tick;
    int guide_odo, guide_near, guide_far, gap_odo;
    unsigned edge_fields, gap_fields;
    uint32_t missed_slots, max_tick_gap_ms;
    bool imu_seen, camera_ready;
} Vehicle;

typedef struct {
    uint32_t ms, frame, tick_gap_ms, missed_slots;
    int phase, fault, corners, near_x, far_x, left, right, yaw_cdps, battery_cv;
} VehicleTrace;

#ifdef __TASKING__
#pragma section all "cpu0_dsram"
#endif
static Vehicle vehicle;
static Pixel frame[BOARD_FRAME_BYTES];
/* Inspect via debugger. Emit one record after each decision and on a terminal fault. */
static volatile VehicleTrace trace[TRACE_CAPACITY];
static volatile uint32_t trace_count;
#ifdef __TASKING__
#pragma section all restore
#pragma section all "cpu1_dsram"
#endif
static Pixel next_frame[BOARD_FRAME_BYTES];
#ifdef __TASKING__
#pragma section all restore
#endif
_Static_assert(sizeof trace <= 4096, "Diagnostic RAM budget exceeded");

static int clamp_int(int value, int min, int max)
{
    return value < min ? min : value > max ? max : value;
}

static int abs_int(int value)
{
    return value < 0 ? -value : value;
}

static void record_trace(const Vehicle *v, uint32_t now, int battery_cv)
{
    const uint32_t slot = trace_count;
    trace[slot % TRACE_CAPACITY] = (VehicleTrace){
        now, v->frame_sequence, v->max_tick_gap_ms, v->missed_slots,
        v->route.phase, v->route.fault, v->route.corners, v->view.near_x, v->view.far_x,
        v->wheel[0].speed, v->wheel[1].speed, v->filtered_yaw, battery_cv
    };
    trace_count = slot + 1;
}

static void stop(Vehicle *v, enum Fault fault)
{
    trip(&v->route, fault);
    board_drive_cut();
    v->duty[0] = v->duty[1] = v->fan_duty = 0;
    v->target[0] = v->target[1] = 0;
    v->fan_ramp_ms = 0;
    record_trace(v, board_now_ms(), board_battery_cv());
}

static void update_inertial(Vehicle *v, bool active)
{
    int accel_mg[3], gyro_cdps[3];
    if (!board_imu_sample(accel_mg, gyro_cdps)) return;

    uint32_t now = board_now_ms();
    bool quiet = v->route.phase == WAIT && abs_int(v->wheel[0].speed) < 70 &&
                 abs_int(v->wheel[1].speed) < 70;
    int norm = 0;
    for (int i = 0; i < 3; ++i) {
        norm += accel_mg[i] * accel_mg[i];
        if (abs_int(gyro_cdps[i]) > 300) quiet = false;
    }
    quiet = quiet && norm >= 850 * 850 && norm <= 1150 * 1150;

    int vertical = 0;
    for (int i = 0; i < 3; ++i) {
        if (quiet) v->gravity_mg[i] += (accel_mg[i] - v->gravity_mg[i]) / (v->quiet_samples + 1);
        vertical += gyro_cdps[i] * v->gravity_mg[i];
    }
    vertical /= 1000;
    if (quiet) {
        v->bias_sum += vertical;
        if (++v->quiet_samples == 32) {
            v->bias = v->bias_sum / 32;
            v->bias_samples = 32;
            v->bias_sum = v->quiet_samples = 0;
        }
    } else {
        v->bias_sum = v->quiet_samples = 0;
    }
    int yaw = vertical - v->bias;
    uint32_t elapsed = now - v->imu_ms;
    if (active && v->imu_seen && elapsed <= IMU_MAX_AGE_MS)
        v->route.heading_mdeg += yaw * (int)elapsed / 100;
    v->imu_seen = true;
    v->imu_ms = now;
    v->yaw_cdps = yaw;
}

static bool imu_ready(const Vehicle *v, uint32_t now)
{
    return v->imu_seen && v->bias_samples >= 12 &&
           sample_is_fresh(v->imu_ms, now, IMU_MAX_AGE_MS);
}

static void update_wheels(Vehicle *v, bool active, int delta[2], int dt, int cv, uint32_t now)
{
    RouteControl *route = &v->route;
    if (route->phase == APPROACH && !route->misses && route->age_ms <= 26000 &&
        sample_is_fresh(v->fresh_view_ms, now, LOST_LINE_COAST_MS)) {
        int dl = v->count[0] - route->left0;
        int dr = v->count[1] - route->right0;
        if ((dl + dr) / 2 >= route->approach_count && abs_int(dl - dr) <= 4000)
            begin_left(route, v->count[0], v->count[1], cv);
    }
    if (route->phase == PIVOT && (!route->misses || route->left_command || route->right_command))
        rolling_left(route, v->filtered_yaw, dt);

    int goal[2] = {route->left_command, route->right_command};
    if (goal[0] || goal[1]) {
        const int damping = route->phase == PIVOT &&
                            route->heading_mdeg - route->pivot_start_mdeg > 50000 ? 6 : 2;
        int correction;
        if ((route->phase == STRAIGHT || route->phase == FINAL_LINE) && !route->misses) {
            int rotated = clamp_int(route->heading_mdeg - route->guide_heading, -20000, 20000);
            correction = clamp_int((route->yaw_goal - v->filtered_yaw) / 20 - rotated / 18, -1000, 1000);
        } else {
            correction = clamp_int((route->yaw_goal - v->filtered_yaw) * damping / 100, -550, 550);
        }
        goal[0] = clamp_int(goal[0] - correction, 0, MAX_WHEEL_SPEED);
        goal[1] = clamp_int(goal[1] + correction, 0, MAX_WHEEL_SPEED);
    }

    int age = (int)(now - v->fresh_view_ms);
    if (active) v->guide_cut = 0;
    if (active && route->misses) {
        int reason = route->phase == APPROACH ? (age > LOST_LINE_COAST_MS ? 2 : 0) :
                     guide_limit(route, age, lap_odo(v->count[0], v->count[1]));
        if (reason) {
            goal[0] = goal[1] = 0;
            v->guide_cut = (unsigned)reason;
        }
    }
    int fresh_ms = !route->misses && cruise_stripe(v->view) && !route->preview_row &&
                   abs_int(route->heading_mdeg - route->guide_heading) <= 7000 ? 165 : 125;
    if ((route->phase == STRAIGHT || route->phase == FINAL_LINE) && age > fresh_ms) {
        int cap = clamp_int(8000 - 40 * clamp_int(age - fresh_ms, 0, 200), 1600, 8000);
        if (goal[0] + goal[1] > 2 * cap) {
            goal[0] = clamp_int(cap + (goal[0] - goal[1]) / 2, 1, 2 * cap - 1);
            goal[1] = 2 * cap - goal[0];
        }
    }

    if (!active || v->fan_duty < FAN_RUN_PERMILLE)
        goal[0] = goal[1] = 0;
    else if (!board_fan_signal_ok()) {
        stop(v, FAN_SIGNAL);
        return;
    }

    if (goal[0] || goal[1]) {
        RouteView recent = v->view;
        if (!sample_is_fresh(v->fresh_view_ms, now, LOST_LINE_COAST_MS)) recent.valid = 0;
        shape_wheel_targets(goal, v->target, dt,
                            route->phase == STRAIGHT || route->phase == FINAL_LINE,
                            recent, v->filtered_yaw, &v->settle_ms);
    }

    const int balance = wheel_balance(v->wheel, goal);
    const bool line_load = !route->misses && (v->view.valid || route->phase == APPROACH) && route->phase != PIVOT;
    const bool corner_load = route->phase == PIVOT && !route->misses && route->yaw_goal > 0;
    const int cpr[2] = {LEFT_COUNTS_PER_REV, RIGHT_COUNTS_PER_REV};
    for (int i = 0; i < 2; ++i) {
        WheelLoop *wheel = &v->wheel[i];
        int requested;
        int breakaway = line_load ? (i ? RIGHT_BREAKAWAY : LEFT_BREAKAWAY) : 0;
        if (corner_load) breakaway = i ? OUTER_BREAKAWAY : 90;
        v->duty[i] = speed_update(wheel, goal[i], delta[i], cpr[i], dt,
                                  i ? -balance : balance, breakaway, &requested);
        v->target[i] = requested;
        if (wheel->stall_ms > 700) { stop(v, NO_PROGRESS); return; }
        if (goal[i] && wheel->speed * wheel->sign < -1600 && wheel->sign_ms > 220) {
            stop(v, WRONG_WAY);
            return;
        }
    }
    if (!active) return;

    v->fan_ramp_ms = clamp_int(v->fan_ramp_ms + dt, 0, FAN_LEAD_MS);
    v->fan_duty = v->fan_ramp_ms * FAN_RUN_PERMILLE / FAN_LEAD_MS;
    if (!board_drive_apply(v->duty[0], v->duty[1], v->fan_duty))
        stop(v, board_drive_expired() ? DRIVE_EXPIRED : MOTOR_CLOCK);
}

static void control_tick(Vehicle *v, uint32_t now)
{
    uint32_t elapsed = now - v->last_tick;
    uint32_t late = (now - v->next_tick) / WHEEL_PERIOD_MS;
    v->next_tick += (late + 1) * WHEEL_PERIOD_MS;
    v->last_tick = now;
    if (elapsed > v->max_tick_gap_ms) v->max_tick_gap_ms = elapsed;
    v->missed_slots += late;
    int dt = elapsed > 1000 ? 1000 : elapsed == 0 ? 1 : (int)elapsed;

    const bool active = v->route.phase > WAIT && v->route.phase < PARKED;
    update_inertial(v, active);
    v->filtered_yaw += (v->yaw_cdps - v->filtered_yaw) / 4;
    uint32_t checked = board_now_ms();
    int cv = 0;
    if (active) {
        cv = board_battery_cv();
        if (board_drive_expired() || ((v->duty[0] || v->duty[1]) &&
            !sample_is_fresh(v->fresh_view_ms, checked, VIEW_MAX_AGE_MS))) { stop(v, DRIVE_EXPIRED); return; }
        if (board_key_pressed()) { stop(v, KEY_STOP); return; }
        if (!imu_ready(v, checked)) { stop(v, IMU_LOST); return; }
        if (cv < MIN_BATTERY_CV || cv > MAX_BATTERY_CV) { stop(v, VOLTAGE); return; }
    }
    int delta[2];
    board_encoder_delta(delta);
    v->count[0] += delta[0];
    v->count[1] += delta[1];
    update_wheels(v, active, delta, dt, cv, checked);
}

static void vision_tick(Vehicle *v, uint32_t now)
{
    uint32_t dt = now - v->last_decision;
    uint32_t sequence = 0, completed = 0;
    bool has_next = false;
    if (dt < VISION_INTERVAL_MS) return;
    bool captured = v->camera_ready &&
                    board_camera_take(frame, next_frame, &has_next, &sequence, &completed) &&
                    sequence != v->frame_sequence &&
                    sample_is_fresh(completed, board_now_ms(), CAMERA_WAIT_MS);
    if (!captured && dt < VISION_INTERVAL_MS + CAMERA_WAIT_MS) return;

    int sampled_heading = v->route.heading_mdeg;
    v->last_decision = now;
    v->view = (RouteView){0, 48, 48, -1, -1, -1, 0, 0};
    v->route.paired_edges = 0;
    if (captured) {
        v->frame_sequence = sequence;
        RouteControl *s = &v->route;
        RouteView view = {0, 48, 48, -1, -1, -1, 0, 0};
        int icon = 0;
        int near_exit = s->corners && s->age_ms < 2000 &&
                        (s->phase == STRAIGHT || s->phase == FINAL_LINE);
        int late = s->phase == PIVOT && s->heading_mdeg - s->pivot_start_mdeg >= 75000;
        int follow = s->phase == STRAIGHT || s->phase == FINAL_LINE;
        int mode = ((s->phase == PIVOT || near_exit) ? FIND_EXIT : 0) |
                   ((late || follow) ? FIND_COMPONENT : 0);
        s->paired_edges = vision_analyse(frame, &view, mode, s->phase != WAIT ? &icon : 0, 0);
        if (s->paired_edges == OBJECT_GUIDE && late && has_next) {
            RouteView other = {0};
            other.threshold = vision_adaptive_cut(next_frame);
            if (vision_component_guide(next_frame, &other, 0) &&
                vision_agree_on_guide(view, other)) {
                s->paired_edges = MATCHING_FIELDS;
            } else {
                view.valid = 0;
                s->paired_edges = 0;
            }
        }
        int odo = lap_odo(v->count[0], v->count[1]);
        int advance = odo - v->guide_odo;
        if (follow && !s->paired_edges &&
            v->guide_tick && now - v->guide_tick <= 650 && advance >= 0 && advance <= 8500) {
            RouteView candidate = view;
            int leaving = v->gap_tick && now - v->gap_tick <= 320 &&
                          odo >= v->gap_odo && odo - v->gap_odo <= RIGHT_COUNTS_PER_REV;
            int proof = vision_recover_guide(frame, &candidate, v->guide_near,
                                             v->guide_far, leaving, 0);
            if (proof && has_next) {
                RouteView other;
                vision_analyse(next_frame, &other, 0, 0, 0);
                if (vision_recover_guide(next_frame, &other, v->guide_near,
                                         v->guide_far, leaving, 0) == proof &&
                    vision_agree_on_guide(candidate, other)) {
                    view = candidate;
                    if (proof == 5 || proof == 6) view.valid = PAIRED_GAP;
                    if (proof == 4) v->edge_fields++;
                    else v->gap_fields++;
                    if (proof == 5) {
                        v->gap_tick = now;
                        v->gap_odo = odo;
                    }
                }
            }
        }
        if (follow && view.valid != PAIRED_GAP &&
            (view.valid == 2 || !view.valid || view.support < 35) &&
            !s->preview_row && !s->paired_edges && view.elbow_y < 0 && has_next) {
            RouteView candidate = view;
            int proof = vision_current_pair(frame, next_frame, &candidate, 0);
            if (proof >= 8 && (!v->guide_tick || !v->fresh_view_ms ||
                !accept_upper_pair(&v->upper, s, candidate, proof, v->guide_odo, v->guide_near,
                                   v->guide_far, (int)(now - v->guide_tick), odo,
                                   (int)(now - v->fresh_view_ms), completed, 1u,
                                   sampled_heading))) {
                proof = 0;
            }
            if (proof) view = candidate;
            if (proof == 5) {
                view.valid = PAIRED_GAP;
                v->gap_fields++;
                v->gap_tick = now;
                v->gap_odo = odo;
            }
        }
        if (!follow && s->phase != WAIT) {
            v->guide_tick = 0;
            v->gap_tick = 0;
            v->upper.samples = 0;
        } else if (view.valid == 1 && view.elbow_y < 0 && view.support >= 35) {
            v->guide_tick = now;
            v->guide_odo = odo;
            v->guide_near = view.near_x;
            v->guide_far = view.far_x;
            v->upper.samples = 0;
            v->gap_tick = 0;
        }
        /* A symmetric component narrowing into a measured far stripe has a
           centre even when the ordinary narrow-stripe tracker has few rows. */
        if (follow && s->paired_edges == OBJECT_GUIDE && view.side_y < 0 && view.support < 35)
            view.valid = COMPONENT_STEM;
        v->frames++;
        if (s->phase != WAIT)
            observe_icon(&v->icon_log, icon, s->corners, odo, (int)v->frames);
        v->view = view;
    }

    int cv = board_battery_cv();
    uint32_t decide_now = board_now_ms();
    bool usable = captured && (v->route.phase != WAIT || imu_ready(v, decide_now));
    route_decide_timed(&v->route, v->view, usable, board_key_pressed(), cv,
                       dt > 10000 ? 10000 : (int)dt, v->count[0], v->count[1],
                       v->duty[0] >= 140 || v->duty[1] >= 140,
                       (int)(decide_now - v->fresh_view_ms));
    if (usable && v->view.valid && !v->route.misses &&
        (v->route.phase == STRAIGHT || v->route.phase == FINAL_LINE))
        v->route.guide_heading = sampled_heading;
    if (captured && (v->view.valid || v->route.phase == APPROACH || v->route.phase == PIVOT))
        v->fresh_view_ms = completed;

    if (v->route.phase >= PARKED) {
        board_drive_cut();
        v->duty[0] = v->duty[1] = v->fan_duty = 0;
        v->target[0] = v->target[1] = 0;
    } else if (!v->route.left_command && !v->route.right_command) {
        board_wheels_off();
        v->duty[0] = v->duty[1] = 0;
    }
    record_trace(v, board_now_ms(), cv);
}

void vehicle_app_run(void)
{
    Vehicle *v = &vehicle;
    const bool drive_ready = board_drive_init();
    board_display_init();
    if (!drive_ready) {
        stop(v, MOTOR_CLOCK);
    } else if (!board_io_init()) {
        stop(v, IMU_LOST);
    } else {
        v->camera_ready = board_camera_init();
        if (!v->camera_ready) stop(v, NO_CAMERA);
        else board_display_status("Waiting for S3  ", 0);
    }
    uint32_t now = board_now_ms();
    v->last_tick = v->last_decision = now;
    v->next_tick = now + WHEEL_PERIOD_MS;

    while (v->route.phase < PARKED) {
        now = board_now_ms();
        if ((int32_t)(now - v->next_tick) >= 0) control_tick(v, now);
        if (v->route.phase < PARKED) vision_tick(v, board_now_ms());
    }
    board_drive_cut();
    board_display_status(v->route.phase == PARKED ? "Parked          " : "Fault           ",
                         (unsigned)v->route.fault);
    for (;;) { /* Terminal state remains latched until reset. */ }
}
