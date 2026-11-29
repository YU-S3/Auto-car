#include "vehicle_app.h"

#include "../board/board.h"
#include "../control/outer_lap.h"
#include "../control/outer_lap_params.h"
#include "../control/vision.h"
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
    int gravity_mg[3];
    int bias_samples, quiet_samples, bias_sum, bias, yaw_cdps, filtered_yaw;
    int fan_ramp_ms, fan_duty;
    uint32_t last_tick, next_tick, last_decision, imu_ms, fresh_view_ms, frame_sequence;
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

static void update_wheels(Vehicle *v, bool active, int delta[2], int dt, uint32_t now)
{
    RouteControl *route = &v->route;
    if (route->phase == PIVOT && !route->misses) rolling_left(route, v->filtered_yaw, dt);

    int goal[2] = {route->left_command, route->right_command};
    if (goal[0] || goal[1]) {
        const int damping = route->phase == PIVOT &&
                            route->heading_mdeg - route->pivot_start_mdeg > 50000 ? 6 : 2;
        const int correction = clamp_int((route->yaw_goal - v->filtered_yaw) * damping / 100, -550, 550);
        goal[0] = clamp_int(goal[0] - correction, 0, MAX_WHEEL_SPEED);
        goal[1] = clamp_int(goal[1] + correction, 0, MAX_WHEEL_SPEED);
    }
    if (!active || v->fan_duty < FAN_RUN_PERMILLE ||
        (route->misses && !sample_is_fresh(v->fresh_view_ms, now, LOST_LINE_COAST_MS)))
        goal[0] = goal[1] = 0;
    else if (!board_fan_signal_ok()) {
        stop(v, FAN_SIGNAL);
        return;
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
    if (active) {
        int cv = board_battery_cv();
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
    update_wheels(v, active, delta, dt, checked);
}

static void vision_tick(Vehicle *v, uint32_t now)
{
    uint32_t dt = now - v->last_decision;
    uint32_t sequence, completed;
    if (dt < VISION_INTERVAL_MS) return;
    bool captured = v->camera_ready && board_camera_take(frame, &sequence, &completed) &&
                    sequence != v->frame_sequence && sample_is_fresh(completed, board_now_ms(), CAMERA_WAIT_MS);
    if (!captured && dt < VISION_INTERVAL_MS + CAMERA_WAIT_MS) return;

    v->last_decision = now;
    v->view = (RouteView){0, 48, 48, -1, -1, -1, 0, 0};
    if (captured) {
        v->frame_sequence = sequence;
        v->view = route_view(frame);
    }
    int cv = board_battery_cv();
    bool usable = captured && (v->route.phase != WAIT || imu_ready(v, board_now_ms()));
    route_decide(&v->route, v->view, usable, board_key_pressed(), cv,
                 dt > 10000 ? 10000 : (int)dt, v->count[0], v->count[1],
                 v->duty[0] >= 140 || v->duty[1] >= 140);
    if (captured && (v->view.valid || v->route.phase == APPROACH || v->route.phase == PIVOT))
        v->fresh_view_ms = completed;

    if (v->route.phase >= PARKED) board_drive_cut();
    else if (!v->route.left_command && !v->route.right_command) {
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
