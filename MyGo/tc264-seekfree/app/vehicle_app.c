/**
 * @file vehicle_app.c
 * @brief 双核协同整车调度器：CPU0 2/5 ms 惯导/轮速/安全闭环 + CPU1 视觉采集/双场恢复 + 无锁邮箱。
 *
 * 数据流（双核解耦）：
 *   - CPU1 (vehicle_vision_run / step)：board_camera -> vision / vision_features -> VisionMailbox
 *   - CPU0 (vehicle_app_run / control_tick)：IMU / Encoder -> ControlHintMailbox / numbered_course -> wheel_speed -> board_drive
 * 并发与安全：
 *   - frame[11.5KB]、next_frame[11.5KB] 与 VisionWorker 独占 cpu1_dsram，彻底零抢占 CPU0 实时控制环；
 *   - 执行器输出、状态机 Vehicle.route 与硬件看门狗仅由 CPU0 独占写入；
 *   - 通过 MYGO_DUAL_CORE 编译开关使主机单线程测试与真实双核共用同一套无锁 Ping-Pong 邮箱路径。
 */
#include "vehicle_app.h"
#include "ipc_mailbox.h"

#include "../board/board.h"
#include "../control/icon_log.h"
#include "../control/outer_lap.h"
#include "../control/outer_lap_params.h"
#include "../control/numbered_course.h"
#include "../control/route_plan.h"
#include "../control/vision.h"
#include "../control/vision_features.h"
#include "../control/wheel_speed.h"
#include "../control/course_dynamics.h"
#include "../control/chassis_allocator.h"
#include "../control/pose_history.h"
#if defined(MYGO_UNIFIED_ROUTE) && MYGO_UNIFIED_ROUTE
#include "../control/segment_route.h"
#include "../control/corner_controller.h"
#endif

#include <math.h>
#ifdef __TASKING__
#include "IfxStm.h"
#endif

/* 阶段 3.2：照片拓扑路线模式开关（0=精密速度表与视觉重定位；1=route_plan 照片转向表+视觉路口+陀螺转角） */
#ifndef MYGO_ROUTE_PLAN_MODE
#define MYGO_ROUTE_PLAN_MODE 0
#endif

#ifndef MYGO_UNIFIED_ROUTE
#define MYGO_UNIFIED_ROUTE 0
#endif

#ifndef MYGO_UNIFIED_KNOWN_LENGTHS
#define MYGO_UNIFIED_KNOWN_LENGTHS 0
#endif

#if MYGO_UNIFIED_ROUTE && MYGO_ROUTE_PLAN_MODE
#error Select either MYGO_UNIFIED_ROUTE=1 or MYGO_ROUTE_PLAN_MODE=1, not both.
#endif

/* ==================== 调度周期与安全超时常量 ==================== */
enum {
    VISION_INTERVAL_MS = MYGO_VISION_INTERVAL_MS, /* 视觉决策最小间隔 (ms)：低速 55ms / 高速 12ms */
    PHOTO_HISTORY_CAPACITY = 96,
    PHOTO_MAX_OBSERVATION_MS = 175,
    PHOTO_MAX_FIELD_GAP_MS = 35,
    CAMERA_WAIT_MS = 100,       /* 等待单次采图完成的超时容限 (ms) */
    IMU_MAX_AGE_MS = 220,       /* IMU 新鲜度上限 (ms) */
    VIEW_MAX_AGE_MS = 450,      /* 轮组驱动期间允许的最长视觉滞后 (ms)，超时触发 DRIVE_EXPIRED */
    FAN_RUN_PERMILLE = 350,     /* 负压风机目标占空比 (35%) */
    FAN_LEAD_MS = 450,          /* 发车时风机先行爬坡时间 (ms)，未满前禁止轮组出力 */
    MIN_BATTERY_CV = 720,       /* 最低允许电池电压 7.20 V */
    MAX_BATTERY_CV = 1260,      /* 最高允许电池电压 12.60 V */
    TILT_MIN_PROJ_MG = 650,     /* 沿标定重力方向最小加速度投影阈值 (~49.5° 倾角) */
    TILT_HOLD_MS = 120,         /* 姿态倾仰/翘头保护连续触发时长阈值 (ms) */
    TRACE_CAPACITY = MYGO_ROUTE_PLAN_MODE ? 40 : 64         /* 调试诊断环形缓冲深度 */
};

_Static_assert((int)BOARD_FRAME_WIDTH == (int)WIDTH &&
               (int)BOARD_FRAME_HEIGHT == (int)HEIGHT, "Camera grid mismatch");

/* ==================== 整车运行时状态、视觉从核状态与 RAM 分配 ==================== */

typedef struct {
    RouteControl route;
    CourseFollower course;
    RoutePlanState plan;
    int heading_remainder;
    RouteView view;
    WheelLoop wheel[2];
    ChassisAllocator chassis;
    StraightTD straight_td;
    int count[2];              /* 左右轮累计编码器里程（前进为正） */
    int duty[2];               /* 左右轮当前输出占空比 (‰) */
    int target[2];             /* 上一控制周期经整形后的轮速目标 (mrps) */
    int gravity_mg[3];         /* 静置阶段标定的三轴重力投影向量 (mg) */
    int bias_samples, quiet_samples, bias_sum, bias, yaw_cdps, filtered_yaw;
    int fan_ramp_ms, fan_duty;
    int tilt_ms;               /* 持续倾仰/翘头累计时长 (ms) */
    uint32_t last_tick, next_tick, last_decision, imu_ms, fresh_view_ms, frame_sequence, frames;
    uint32_t last_mbox_seq, reset_gen;
    uint32_t missed_slots, max_tick_gap_ms;
#if MYGO_ROUTE_PLAN_MODE
    uint32_t photo_start_ms, photo_line_ms, photo_view_ms, photo_gap_ms, photo_uncertainty_ms;
    RouteView photo_view;
    PoseHistory photo_poses;
    float photo_corner_x, photo_corner_y, photo_pending_x, photo_pending_y;
    uint32_t photo_pending_sequence;
    uint32_t photo_corner_sequence;
    int photo_corner_step;
    int photo_exit_near, photo_exit_far, photo_exit_step;
    int photo_yaw_ref, photo_mean, photo_reason, photo_phase, photo_exit_confirmations;
    int photo_ports, photo_junction_row;
    float photo_prev_yaw, photo_yaw_slope;
#elif MYGO_UNIFIED_ROUTE
    PoseHistory unified_poses;
    SegmentRoute unified_route;
    CornerController unified_ctrl;
    UnifiedControlOutput unified_out;
    uint32_t unified_view_ms, unified_gap_ms, unified_uncertainty_ms;
    RouteView unified_view;
    uint8_t unified_flash_saved;
    int unified_speed_scale_permille;
#endif
    bool imu_seen, camera_ready;
} Vehicle;

typedef struct {
    UpperHistory upper;        /* 双场上沿拟合连续性历史（CPU1 私有） */
    IconLog icon_log;          /* 印刷元件里程去重日志（CPU1 私有，不参与控制） */
    uint32_t last_vision_ms, last_camera_seq, guide_tick, gap_tick, frames, reset_gen;
    int guide_odo, guide_near, guide_far, gap_odo;
    unsigned edge_fields, gap_fields;
    uint32_t last_delivery_ms;
#if MYGO_CAMERA_CONTINUOUS
    uint32_t previous_observed, previous_end;
    bool previous_in_next;
#endif
} VisionWorker;

typedef struct {
    uint32_t ms, frame, tick_gap_ms, missed_slots;
    int phase, fault, corners, near_x, far_x, left, right, yaw_cdps, battery_cv;
#if MYGO_ROUTE_PLAN_MODE
    int photo_phase, photo_reason, photo_mean, photo_yaw_ref, photo_confirmations;
    uint32_t observation_age_ms, delivery_gap_ms;
    int ports, junction_row;
#endif
} VehicleTrace;

#ifdef __TASKING__
#pragma section all "cpu0_dsram"
#endif
static Vehicle vehicle;
static VisionMailbox vision_mbox;
static ControlHintMailbox hint_mbox;
static volatile uint32_t cpu0_init_done;
static volatile uint32_t cpu0_shutdown;
static uint32_t global_reset_gen = 1u;
/* 供调试器在故障/停车后回读：每次视觉决策后及触发停机时写入一条记录 */
static volatile VehicleTrace trace[TRACE_CAPACITY];
static volatile uint32_t trace_count;
/* Read after stop. Durations are STM ticks on target and fake milliseconds on host. */
static volatile struct {
    uint32_t taken, published, consumed, sequence_gaps, heavy_frames;
    uint32_t take_max, vision_max, control_age_max_ms;
    uint32_t stm_ticks_per_ms;
    uint32_t take_hist_ms[33], vision_hist_ms[33], control_age_hist_ms[33];
} vision_timing;
#ifdef __TASKING__
#pragma section all restore
#pragma section all "cpu1_dsram"
#endif
static Pixel frame[BOARD_FRAME_BYTES];      /* 11,520 B 主帧图像缓冲（独占 CPU1 DSPR） */
static Pixel next_frame[BOARD_FRAME_BYTES]; /* 11,520 B 次场图像缓冲（独占 CPU1 DSPR） */
static VisionWorker vision_worker;          /* CPU1 视觉状态机私有工作区 */
#ifdef __TASKING__
#pragma section all restore
#endif
_Static_assert(sizeof trace <= 4096, "Diagnostic RAM budget exceeded");

static uint32_t vision_clock(void)
{
#ifdef __TASKING__
    return IfxStm_getLower(&MODULE_STM1);
#else
    return board_now_ms();
#endif
}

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
#if MYGO_ROUTE_PLAN_MODE
        , v->photo_phase, v->photo_reason, v->photo_mean, v->photo_yaw_ref,
        v->photo_exit_confirmations, now - v->photo_line_ms, v->photo_gap_ms,
        v->photo_ports, v->photo_junction_row
#endif
    };
    trace_count = slot + 1;
}

static void publish_control_hint(const Vehicle *v)
{
    ControlHint hint = {
        v->route.phase,
        v->route.corners,
        v->route.age_ms,
        v->route.heading_mdeg,
        v->route.pivot_start_mdeg,
        lap_odo(v->count[0], v->count[1]),
        v->route.preview_row,
        v->route.exit_lock_ms,
        v->route.guide_distance,
        v->route.guide_heading,
        v->route.unseen_ms,
        v->route.turn_dir,
        v->fresh_view_ms,
        v->reset_gen,
        v->camera_ready,
        v->course.search_bend, v->course.exit_near_hint, v->course.exit_far_hint,
        v->yaw_cdps, v->last_tick, -1
    };
#if MYGO_ROUTE_PLAN_MODE
    hint.exit_bend = v->photo_exit_step;
    hint.exit_near_hint = v->photo_exit_near;
    hint.exit_far_hint = v->photo_exit_far;
    hint.photo_step = v->plan.step_idx;
#elif MYGO_UNIFIED_ROUTE
    hint.exit_bend = v->unified_out.search_bend;
    hint.exit_near_hint = v->unified_out.exit_near_hint;
    hint.exit_far_hint = v->unified_out.exit_far_hint;
    hint.photo_step = v->unified_route.active_idx;
#endif
    control_hint_publish(&hint_mbox, &hint);
}

/* 紧急/终态停机：锁存故障码、硬件切断 PWM 与风机、通知 CPU1 退出并记录最后一条诊断帧 */
static void stop(Vehicle *v, enum Fault fault)
{
    trip(&v->route, fault);
    board_drive_cut();
    v->duty[0] = v->duty[1] = v->fan_duty = 0;
    v->target[0] = v->target[1] = 0;
    v->course.speed_integral = 0.f;
    chassis_allocator_reset(&v->chassis);
    straight_td_reset(&v->straight_td);
    v->fan_ramp_ms = 0;
    cpu0_shutdown = 1u;
    MYGO_DSYNC();
    publish_control_hint(v);
    record_trace(v, board_now_ms(), board_battery_cv());
}

/* ==================== 5 ms 惯导采样与航向积分 ==================== */

/* 读取 IMU 六轴数据：WAIT 静置期自适应标定重力矢量与竖直轴陀螺零偏；运行期积分更新航向角 */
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
    int proj_mg = 0;
    for (int i = 0; i < 3; ++i) {
        if (quiet) v->gravity_mg[i] += (accel_mg[i] - v->gravity_mg[i]) / (v->quiet_samples + 1);
        vertical += gyro_cdps[i] * v->gravity_mg[i];
        proj_mg += accel_mg[i] * v->gravity_mg[i];
    }
    vertical /= 1000;
    proj_mg /= 1000;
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
    if (active && v->imu_seen && elapsed <= IMU_MAX_AGE_MS) {
        int numerator = (v->yaw_cdps + yaw) * (int)elapsed + v->heading_remainder;
        v->route.heading_mdeg += numerator / 200;
        v->heading_remainder = numerator % 200;
        if (v->gravity_mg[0] || v->gravity_mg[1] || v->gravity_mg[2]) {
            v->tilt_ms = proj_mg < TILT_MIN_PROJ_MG ? v->tilt_ms + (int)elapsed : 0;
        }
    } else if (!active) {
        v->tilt_ms = 0;
    }
    v->imu_seen = true;
    v->imu_ms = now;
    v->yaw_cdps = yaw;
}

static bool imu_ready(const Vehicle *v, uint32_t now)
{
    return v->imu_seen && v->bias_samples >= 12 &&
           sample_is_fresh(v->imu_ms, now, IMU_MAX_AGE_MS);
}

static void refresh_monitor(const Vehicle *v, const char *status, uint8_t page, uint32_t now)
{
    BoardDisplayTelemetry telemetry = {
        status,
        (unsigned)v->route.fault,
        v->route.phase,
        v->route.corners,
        v->wheel[0].speed,
        v->wheel[1].speed,
        v->duty[0],
        v->duty[1],
        v->fan_duty,
        board_battery_cv(),
        v->route.heading_mdeg,
        v->filtered_yaw,
        v->bias,
        v->gravity_mg[2],
        v->frames,
        v->max_tick_gap_ms,
        v->missed_slots,
        imu_ready(v, now)
    };
    board_display_monitor(&telemetry, page);
}

#if MYGO_ROUTE_PLAN_MODE
static const float photo_counts_to_mm = 72.f / RIGHT_COUNTS_PER_REV;

#define photo_wrap pose_wrap_mdeg
#define photo_radians pose_radians
#define photo_mdeg pose_mdeg

static void photo_record_pose(Vehicle *v, uint32_t now)
{
    pose_history_record(&v->photo_poses, now, lap_odo(v->count[0], v->count[1]),
                        v->route.heading_mdeg, photo_counts_to_mm);
}

static bool photo_pose_at(const Vehicle *v, uint32_t ms, PoseSample *out)
{
    return pose_history_at(&v->photo_poses, ms, WHEEL_PERIOD_MS, out);
}

static float photo_left_mm(int row, int x)
{
    return (STRAIGHT_CENTRE_X - x) * (float)TRACK_LINE_WIDTH_MM / vision_expected_width(row);
}

static int photo_tangent(int near, int far)
{
    return photo_mdeg(atan2f(photo_left_mm(58, far) - photo_left_mm(98, near),
                            (float)(vision_ground_range_mm(58) - vision_ground_range_mm(98))));
}

static void photo_accept_vision(Vehicle *v, const VisionPacket *pkt, uint32_t now)
{
    if (pkt->photo_step != v->plan.step_idx || !pkt->captured ||
        !sample_is_fresh(pkt->observed_ms, now, PHOTO_MAX_OBSERVATION_MS)) return;
    PoseSample pose;
    if (!photo_pose_at(v, pkt->observed_ms, &pose)) return;
    RoutePhotoObservation obs = {
        .frame_seq = pkt->cam_sequence,
        .captured_ms = pkt->observed_ms,
        .uncertainty_ms = pkt->uncertainty_ms,
        .step_idx = pkt->photo_step,
        .capture_odo = pose.odo,
        .capture_heading_mdeg = pose.heading_mdeg,
        .junction = pkt->junction,
        .junction_error_mm = PHOTO_RANGE_ERROR_MM,
    };
    if (obs.junction.detected && obs.junction.cy >= 0 && obs.junction.cy < HEIGHT) {
        obs.junction_range_mm = vision_ground_range_mm(obs.junction.cy);
        obs.junction_strong = obs.junction.cy >= PHOTO_CONFIRM_ROW && obs.junction.confidence >= 75;
    }
    PoseSample exit_pose;
    if (pkt->exit_bend == v->plan.step_idx + 1 && pkt->exit_sequence == obs.frame_seq &&
        v->photo_corner_sequence == v->plan.photo.corner_frame_seq && v->photo_corner_sequence &&
        v->photo_corner_step == v->plan.step_idx &&
        pkt->exit_stripe.far_support &&
        sample_is_fresh(pkt->exit_observed_ms, now, PHOTO_MAX_OBSERVATION_MS) &&
        photo_pose_at(v, pkt->exit_observed_ms, &exit_pose)) {
        const int tangent = photo_tangent(pkt->exit_stripe.near_x, pkt->exit_stripe.far_x);
        const int heading = photo_wrap(exit_pose.heading_mdeg + tangent);
        const float direction = photo_radians(photo_wrap(v->plan.photo.exit_heading_mdeg));
        const float theta = photo_radians(photo_wrap(v->plan.photo.exit_heading_mdeg - exit_pose.heading_mdeg));
        const float dx = exit_pose.x_mm - v->photo_corner_x;
        const float dy = exit_pose.y_mm - v->photo_corner_y;
        const float across = dx * sinf(direction) - dy * cosf(direction);
        const float denom = cosf(theta);
        const float far_offset = denom > .80f
            ? (across + vision_ground_range_mm(58) * sinf(theta)) / denom : 1000.f;
        if (abs_int(photo_wrap(heading - v->plan.photo.exit_heading_mdeg)) <= 15000 &&
            fabsf(photo_left_mm(58, pkt->exit_stripe.far_x) - far_offset) <= 45.f) {
            obs.exit_far = 1;
            obs.uncertainty_ms = pkt->exit_uncertainty_ms;
            obs.exit_near = pkt->exit_stripe.near_support > 0;
            obs.exit_heading_mdeg = heading;
            obs.exit_yaw_ref_mdeg_s = clamp_int(3 * photo_wrap(heading - v->route.heading_mdeg) +
                (obs.exit_near ? (int)(900.f * photo_left_mm(98, pkt->exit_stripe.near_x)) : 0), -55000, 55000);
        }
    }
    route_plan_submit_photo(&v->plan, &obs);
    if (obs.junction_range_mm > 0) {
        const float theta = photo_radians(photo_wrap(pose.heading_mdeg));
        const float left = photo_left_mm(obs.junction.cy, obs.junction.cx);
        v->photo_pending_x = pose.x_mm + obs.junction_range_mm * cosf(theta) - left * sinf(theta);
        v->photo_pending_y = pose.y_mm + obs.junction_range_mm * sinf(theta) + left * cosf(theta);
        v->photo_pending_sequence = obs.frame_seq;
    }
}

static bool photo_corner_vector(const Vehicle *v, float *along, float *across)
{
    if (!v->photo_corner_sequence || v->photo_corner_sequence != v->plan.photo.corner_frame_seq ||
        v->photo_corner_step != v->plan.step_idx) return false;
    const float forward = photo_radians(photo_wrap(v->plan.photo.exit_heading_mdeg));
    const float dx = v->photo_poses.x_mm - v->photo_corner_x;
    const float dy = v->photo_poses.y_mm - v->photo_corner_y;
    *along = dx * cosf(forward) + dy * sinf(forward);
    *across = dx * sinf(forward) - dy * cosf(forward);
    return true;
}

static void photo_exit_hint(Vehicle *v, bool looking, bool anchored, float across)
{
    v->photo_exit_step = 0;
    const int err = photo_wrap(v->plan.photo.exit_heading_mdeg - v->route.heading_mdeg);
    if (!looking || !anchored || abs_int(err) > 24000 || fabsf(across) > 180.f) return;
    const float direction = photo_radians(err);
    const float slope = tanf(direction);
    const float offset = across / cosf(direction);
    v->photo_exit_near = STRAIGHT_CENTRE_X - (int)lroundf((offset + vision_ground_range_mm(98) * slope) *
                                                         vision_expected_width(98) / TRACK_LINE_WIDTH_MM);
    v->photo_exit_far = STRAIGHT_CENTRE_X - (int)lroundf((offset + vision_ground_range_mm(58) * slope) *
                                                        vision_expected_width(58) / TRACK_LINE_WIDTH_MM);
    if (v->photo_exit_far >= -8 && v->photo_exit_far < WIDTH + 8) v->photo_exit_step = v->plan.step_idx + 1;
}

static int photo_line_ref(Vehicle *v, bool valid, int dt)
{
    const int heading_error = photo_wrap(v->route.std_heading_mdeg - v->route.heading_mdeg);
    if (!valid || v->photo_phase == PHOTO_PIVOT || v->photo_phase == PHOTO_RECOVERY) {
        straight_td_reset(&v->straight_td);
        return clamp_int(3 * heading_error, -55000, 55000);
    }
    const int tangent = photo_tangent(v->photo_view.near_x, v->photo_view.far_x);
    const float raw_cross = photo_left_mm(98, v->photo_view.near_x);
    straight_td_update(&v->straight_td, raw_cross, 15.f, 1.f, 0.001f * (float)(dt > 0 ? dt : 1));
    const float cross = straight_td_deadband_error(&v->straight_td, 3.0f);
    const float td_damping = -45.f * v->straight_td.v2;
    int ref = clamp_int(3 * tangent + (int)(1100.f * cross + td_damping), -95000, 95000);
    if (abs_int(heading_error) > 15000 && (int64_t)ref * heading_error <= 0)
        ref = clamp_int(heading_error * 3, -55000, 55000);
    return ref;
}

static void photo_wheel_targets(int mean_mm_s, int yaw_ref, int actual_yaw, int max_wheel, int goal[2])
{
    if (mean_mm_s <= 0) return;
    const float wheel_mm = COURSE_WHEEL_DIAMETER_M * 1000.f * 3.14159265f;
    const int mean = (int)lroundf(1000.f * mean_mm_s / wheel_mm);
    const int yaw_command = yaw_ref + clamp_int((yaw_ref - actual_yaw) * 3 / 5, -90000, 90000);
    const int half_delta = (int)lroundf(COURSE_HALF_TRACK_M * 1000000.f * photo_radians(yaw_command) / wheel_mm);
    const int margin = mean < max_wheel / 2 ? mean : max_wheel / 2;
    const int feasible = clamp_int(half_delta, -margin, margin);
    const int max_mean = max_wheel - abs_int(feasible);
    const int base = mean < max_mean ? mean : max_mean;
    goal[0] = base - feasible;
    goal[1] = base + feasible;
}

static void photo_control(Vehicle *v, uint32_t now, int dt, int cv, int goal[2])
{
    RouteControl *r = &v->route;
    if (now - v->photo_start_ms > 120000u) { stop(v, TIME_LIMIT); return; }
    if (now - v->fresh_view_ms > VIEW_MAX_AGE_MS) { stop(v, DRIVE_EXPIRED); return; }
    const bool line = v->photo_view.valid && sample_is_fresh(v->photo_view_ms, now, PHOTO_MAX_OBSERVATION_MS);
    if ((v->photo_phase == PHOTO_STRAIGHT || v->photo_phase == PHOTO_APPROACH || v->photo_phase == PHOTO_TERMINAL) &&
        now - v->photo_line_ms > 440u) { stop(v, NO_LINE); return; }
    int observe_limit = PHOTO_FALLBACK_MM_S;
    if (v->photo_gap_ms) {
        const unsigned elapsed = now - v->fresh_view_ms;
        const unsigned gap = v->photo_gap_ms > elapsed ? v->photo_gap_ms : elapsed;
        observe_limit = PHOTO_CONFIRM_BAND_MM * 1000 / (int)(2u * gap + v->photo_uncertainty_ms + 1u);
    }
    if (!line && observe_limit > PHOTO_FALLBACK_MM_S) observe_limit = PHOTO_FALLBACK_MM_S;
    int scaled_mrps = STRAIGHT_SPEED * MYGO_SPEED_SCALE_PERMILLE / 1000;
    if (cv < 760) scaled_mrps = scaled_mrps * clamp_int(cv - 700, 20, 60) / 60;
    if (scaled_mrps < 1600) scaled_mrps = 1600;
    const RouteStep *step = route_plan_current(&v->plan);
    if (step && step->cruise_rps > 0 && scaled_mrps > step->cruise_rps * 1000) scaled_mrps = step->cruise_rps * 1000;
    float along = 0.f, across = 0.f;
    const bool anchored = photo_corner_vector(v, &along, &across);
    const RoutePhotoInput input = {
        .now_ms = now,
        .odo = lap_odo(v->count[0], v->count[1]),
        .heading_mdeg = r->heading_mdeg,
        .yaw_mdeg_s = v->yaw_cdps * 10,
        .yaw_valid = sample_is_fresh(v->imu_ms, now, 35u),
        .speed_mm_s = (int)((v->wheel[0].speed + v->wheel[1].speed) * .0361283f),
        .cruise_mm_s = (int)(scaled_mrps * .0722566f),
        .observe_limit_mm_s = observe_limit,
        .line_yaw_ref_mdeg_s = photo_line_ref(v, line, dt),
        .exit_progress_valid = anchored,
        .exit_progress_mm = (int)lroundf(along),
    };
    const RoutePhotoCommand cmd = route_plan_tick_photo(&v->plan, &input);
    if (v->photo_pending_sequence && v->photo_pending_sequence == v->plan.photo.corner_frame_seq &&
        v->photo_pending_sequence != v->photo_corner_sequence) {
        v->photo_corner_x = v->photo_pending_x;
        v->photo_corner_y = v->photo_pending_y;
        v->photo_corner_sequence = v->photo_pending_sequence;
        v->photo_corner_step = v->plan.step_idx;
    }
    v->photo_phase = cmd.phase;
    v->photo_reason = cmd.reason;
    v->photo_mean = cmd.mean_mm_s;
    v->photo_yaw_ref = cmd.yaw_ref_mdeg_s;
    v->photo_exit_confirmations = cmd.exit_confirmations;
    if (cmd.reason == PHOTO_REASON_EXIT_CONFIRMED && cmd.exit_confirmations >= 2 &&
        (int32_t)(v->plan.photo.exit_capture_ms - v->photo_line_ms) > 0)
        v->photo_line_ms = v->plan.photo.exit_capture_ms;
    if (cmd.reason == PHOTO_REASON_EXIT_CONFIRMED && cmd.exit_confirmations >= 2)
        v->photo_exit_step = 0;
    if (cmd.phase == PHOTO_FAULT) {
        enum Fault fault = DISTANCE;
        if (cmd.reason == PHOTO_REASON_EXIT_LIMIT) fault = NO_LINE;
        if (cmd.reason == PHOTO_REASON_TURN_LIMIT) fault = TURN_LIMIT;
        stop(v, fault);
        return;
    }
    r->age_ms += dt;
    const int phase = cmd.phase == PHOTO_PIVOT ? PIVOT : cmd.phase == PHOTO_APPROACH ? APPROACH :
                      cmd.phase == PHOTO_TERMINAL ? FINAL_LINE : cmd.phase == PHOTO_PARKED ? PARKED : STRAIGHT;
    if (r->phase != phase) enter_phase(r, phase, v->count[0], v->count[1]);
    if (cmd.reason == PHOTO_REASON_EXIT_CONFIRMED || cmd.phase == PHOTO_RECOVERY)
        r->std_heading_mdeg = cmd.exit_heading_mdeg;
    if (cmd.phase == PHOTO_PIVOT) r->turn_dir = v->plan.photo.direction;
    r->corners = v->plan.step_idx;
    const bool have_corner = photo_corner_vector(v, &along, &across);
    photo_exit_hint(v, cmd.phase == PHOTO_PIVOT || cmd.phase == PHOTO_RECOVERY, have_corner, across);
    r->yaw_goal = cmd.yaw_ref_mdeg_s / 10;
    const int measured = input.yaw_valid ? input.yaw_mdeg_s : cmd.yaw_ref_mdeg_s;
    photo_wheel_targets(cmd.mean_mm_s, cmd.yaw_ref_mdeg_s, measured, MAX_WHEEL_SPEED, goal);
    r->left_command = goal[0];
    r->right_command = goal[1];
}
#elif MYGO_UNIFIED_ROUTE
static const float unified_counts_to_mm = 72.f / RIGHT_COUNTS_PER_REV;

static void unified_load_or_init_route(Vehicle *v, int start_odo, int start_heading_mdeg, uint32_t now)
{
    const int scale = v->unified_speed_scale_permille > 0
                      ? v->unified_speed_scale_permille : MYGO_SPEED_SCALE_PERMILLE;
    SegmentRoutePack pack;
    uint32_t loaded_bytes = 0u;
    if (!board_flash_load_route(&pack, (uint32_t)sizeof(pack), &loaded_bytes) ||
        loaded_bytes != (uint32_t)sizeof(pack) ||
        !segment_route_unpack(&v->unified_route, &pack, MYGO_DEFAULT_SEGMENTS,
                              SEGMENT_DEFAULT_COUNT, scale)) {
        segment_route_init(&v->unified_route, MYGO_DEFAULT_SEGMENTS,
                           SEGMENT_DEFAULT_COUNT, MYGO_UNIFIED_KNOWN_LENGTHS, scale);
    }
    const float wheel_circ = COURSE_WHEEL_DIAMETER_M * 3.14159265f;
    const SpeedProfile sp = mygo_active_speed_profile();
    segment_route_plan_speeds(&v->unified_route, 8.f,
                              sp.accel_rps2 > 0 ? (float)sp.accel_rps2 * wheel_circ : 2.5f,
                              sp.decel_rps2 > 0 ? (float)sp.decel_rps2 * wheel_circ : 3.5f,
                              0.001f * (float)STRAIGHT_SPEED * wheel_circ);
    v->unified_flash_saved = 0u;
    corner_controller_init(&v->unified_ctrl, start_odo, start_heading_mdeg, now);
}

static void unified_accept_vision(Vehicle *v, const VisionPacket *pkt, uint32_t now)
{
    if (!pkt->captured || !sample_is_fresh(pkt->observed_ms, now, PHOTO_MAX_OBSERVATION_MS)) return;
    PoseSample pose;
    if (pkt->junction.detected && pkt->photo_step == v->unified_route.active_idx &&
        pose_history_at(&v->unified_poses, pkt->observed_ms, WHEEL_PERIOD_MS, &pose)) {
        const UnifiedJunctionObs jobs = {
            .junction = pkt->junction,
            .frame_seq = pkt->cam_sequence,
            .observed_ms = pkt->observed_ms,
            .uncertainty_ms = pkt->uncertainty_ms,
            .step_idx = pkt->photo_step,
            .capture_odo = pose.odo,
            .capture_heading_mdeg = pose.heading_mdeg,
            .capture_x_mm = pose.x_mm,
            .capture_y_mm = pose.y_mm,
            .junction_range_mm = (pkt->junction.cy >= 0 && pkt->junction.cy < HEIGHT)
                                 ? vision_ground_range_mm(pkt->junction.cy) : 0,
            .junction_strong = pkt->junction.cy >= PHOTO_CONFIRM_ROW && pkt->junction.confidence >= 75,
        };
        corner_controller_submit_junction(&v->unified_ctrl, &jobs);
    }
    PoseSample exit_pose;
    if (pkt->exit_bend == v->unified_route.active_idx + 1 &&
        pkt->exit_stripe.far_support &&
        sample_is_fresh(pkt->exit_observed_ms, now, PHOTO_MAX_OBSERVATION_MS) &&
        pose_history_at(&v->unified_poses, pkt->exit_observed_ms, WHEEL_PERIOD_MS, &exit_pose)) {
        const UnifiedExitObs eobs = {
            .stripe = pkt->exit_stripe,
            .frame_seq = pkt->exit_sequence ? pkt->exit_sequence : pkt->cam_sequence,
            .observed_ms = pkt->exit_observed_ms,
            .uncertainty_ms = pkt->exit_uncertainty_ms,
            .bend_id = pkt->exit_bend,
            .capture_heading_mdeg = exit_pose.heading_mdeg,
            .capture_x_mm = exit_pose.x_mm,
            .capture_y_mm = exit_pose.y_mm,
        };
        corner_controller_submit_exit(&v->unified_ctrl, &eobs);
    }
}

static enum Fault unified_map_fault(enum UnifiedFault uf)
{
    switch (uf) {
        case UNIFIED_FAULT_NO_LINE:
        case UNIFIED_FAULT_EXIT_LIMIT: return NO_LINE;
        case UNIFIED_FAULT_TURN_LIMIT: return TURN_LIMIT;
        case UNIFIED_FAULT_TIME_LIMIT: return TIME_LIMIT;
        default: return DISTANCE;
    }
}

static void unified_control(Vehicle *v, uint32_t now, int dt, int cv, int goal[2])
{
    RouteControl *r = &v->route;
    if (now - v->fresh_view_ms > VIEW_MAX_AGE_MS) { stop(v, DRIVE_EXPIRED); return; }
    const SpeedProfile sp = mygo_active_speed_profile();
    const float wheel_circ = COURSE_WHEEL_DIAMETER_M * 3.14159265f;
    const bool line_fresh = v->unified_view.valid &&
                            sample_is_fresh(v->unified_view_ms, now, PHOTO_MAX_OBSERVATION_MS);
    const UnifiedControlInput in = {
        .now_ms = now,
        .dt_ms = dt,
        .odo = lap_odo(v->count[0], v->count[1]),
        .heading_mdeg = r->heading_mdeg,
        .yaw_cdps = v->yaw_cdps,
        .yaw_valid = sample_is_fresh(v->imu_ms, now, 35u),
        .wheel_mrps = {v->wheel[0].speed, v->wheel[1].speed},
        .cv = cv,
        .view = v->unified_view,
        .fresh_line = line_fresh,
        .view_ms = v->unified_view_ms,
        .fresh_view_ms = v->fresh_view_ms,
        .gap_ms = v->unified_gap_ms,
        .uncertainty_ms = v->unified_uncertainty_ms,
        .cruise_mps = 0.001f * (float)STRAIGHT_SPEED * wheel_circ,
        .max_wheel_rps = 0.001f * (float)MAX_WHEEL_SPEED,
        .accel_mps2 = sp.accel_rps2 > 0 ? (float)sp.accel_rps2 * wheel_circ : 2.5f,
        .brake_mps2 = sp.decel_rps2 > 0 ? (float)sp.decel_rps2 * wheel_circ : 3.5f,
        .poses = &v->unified_poses,
    };
    v->unified_out = corner_controller_tick(&v->unified_ctrl, &v->unified_route, &in);
    const UnifiedControlOutput *out = &v->unified_out;
    if (out->phase == UNIFIED_FAULT) {
        stop(v, unified_map_fault(out->fault));
        return;
    }
    r->age_ms += dt;
    const int phase = (out->phase == UNIFIED_PIVOT || out->phase == UNIFIED_ARC) ? PIVOT
                    : out->phase == UNIFIED_APPROACH ? APPROACH
                    : out->phase == UNIFIED_TERMINAL ? FINAL_LINE
                    : out->phase == UNIFIED_PARKED ? PARKED : STRAIGHT;
    if (r->phase != phase) enter_phase(r, phase, v->count[0], v->count[1]);
    r->corners = out->segment_idx;
    r->std_heading_mdeg = out->ref_heading_mdeg;
    r->turn_dir = out->turn_dir;
    r->yaw_goal = (int)(out->chassis.yaw_goal * 5729.58f);

    if (out->phase == UNIFIED_PARKED) {
        if (out->save_map_ready && !v->unified_flash_saved) {
            SegmentRoutePack pack;
            const uint32_t bytes = segment_route_pack(&v->unified_route, &pack);
            if (bytes > 0u) (void)board_flash_save_route(&pack, bytes);
            v->unified_flash_saved = 1u;
        }
        return;
    }

    const float mean_rps = out->chassis.target_rps;
    const float diff_rps = out->chassis.yaw_goal * COURSE_HALF_TRACK_M / wheel_circ;
    const float max_wheel = 0.001f * (float)MAX_WHEEL_SPEED;
    goal[0] = (int)(1000.f * chassis_clip(mean_rps - diff_rps, 0.f, max_wheel));
    goal[1] = (int)(1000.f * chassis_clip(mean_rps + diff_rps, 0.f, max_wheel));
    r->left_command = goal[0];
    r->right_command = goal[1];
}
#endif

/* ==================== 5 ms 轮速闭环、陀螺阻尼与目标整形 ==================== */

static void update_wheels(Vehicle *v, bool active, int delta[2], int dt, int cv, uint32_t now)
{
    RouteControl *route = &v->route;
    int goal[2] = {0};
    const int cpr[2] = {LEFT_COUNTS_PER_REV, RIGHT_COUNTS_PER_REV};
    for (int i = 0; i < 2; ++i) wheel_observe(&v->wheel[i], delta[i], cpr[i], dt);
    if (active) {
#if MYGO_ROUTE_PLAN_MODE
        photo_control(v, now, dt, cv, goal);
        if (route->phase == FAULT) return;
#elif MYGO_UNIFIED_ROUTE
        unified_control(v, now, dt, cv, goal);
        if (route->phase == FAULT) return;
#else
        int speeds[2] = {v->wheel[0].speed, v->wheel[1].speed};
        int line = v->view.valid && sample_is_fresh(v->last_decision, now, VISION_INTERVAL_MS + 25u);
        course_control(&v->course, route, v->view, delta, speeds, v->yaw_cdps,
                       now, dt, line, v->frame_sequence, v->duty[0] || v->duty[1], goal);
#endif
        if (route->phase >= PARKED) {
            board_drive_cut();
            v->duty[0] = v->duty[1] = v->fan_duty = 0;
            v->target[0] = v->target[1] = 0;
            v->course.speed_integral = 0.f;
            chassis_allocator_reset(&v->chassis);
            straight_td_reset(&v->straight_td);
            record_trace(v, now, cv);
            return;
        }
    }
    /* 发车前 450 ms 仅风机爬坡；风机就绪后每次控制周期校验电气脉冲反馈 */
    if (!active || v->fan_ramp_ms < FAN_LEAD_MS)
        goal[0] = goal[1] = 0;
    /* Complete the initial probe during spin-up, before the wheels can move. */
    if (active && v->fan_duty >= FAN_RUN_PERMILLE / 2 && !board_fan_signal_ok()) {
        stop(v, FAN_SIGNAL);
        return;
    }

#if MYGO_ROUTE_PLAN_MODE
    /* Photo route shapes its mean accel on the reference targets and feeds the
     * unified yaw-priority chassis_allocate() physics allocator. */
    if (goal[0] || goal[1]) {
        SpeedProfile shape = mygo_active_speed_profile();
        int sum = goal[0] + goal[1];
        const int limit = v->target[0] + v->target[1] + 2 * shape.accel_rps2 * dt;
        if (sum > limit) {
            const int diff = clamp_int(goal[1] - goal[0], -limit, limit);
            goal[0] = (limit - diff) / 2;
            goal[1] = limit - goal[0];
        }
    }
    const int prev_target_sum = v->target[0] + v->target[1];
#endif
    int previous_total = v->duty[0] + v->duty[1];
    int previous_stall[2] = {v->wheel[0].stall_ms, v->wheel[1].stall_ms};
    for (int i = 0; i < 2; ++i) {
        WheelLoop *wheel = &v->wheel[i];
        wheel_record_target(wheel, goal[i], dt);
        v->target[i] = goal[i];
        v->duty[i] = 0;
        if (goal[i] && wheel->speed * wheel->sign < -1600 && wheel->sign_ms > 220) {
            stop(v, WRONG_WAY);
            return;
        }
    }
    if (!active) return;

    /* 按实测 0.8 V / 总占空比压降模型对双轮总占空比做增量预算限流，防止拉低电压误触 7.20 V 停驱 */
    int budget = clamp_int(previous_total + (cv - 738) * 12, 0, 2 * RUN_DUTY_LIMIT);
#if MYGO_ROUTE_PLAN_MODE
    if (goal[0] || goal[1]) {
        const float sec = 0.001f * (float)(dt > 0 ? dt : 1);
        const float target_rps = 0.0005f * (float)(goal[0] + goal[1]);
        const float prev_rps = 0.0005f * (float)prev_target_sum;
        const float mean_rps = 0.0005f * (float)(v->wheel[0].speed + v->wheel[1].speed);
        const float yaw_goal = photo_radians(v->photo_yaw_ref);
        const float raw_slope = chassis_clip((yaw_goal - v->photo_prev_yaw) / sec, -160.f, 160.f);
        v->photo_yaw_slope += (raw_slope - v->photo_yaw_slope) * sec / (.012f + sec);
        v->photo_prev_yaw = yaw_goal;
        const bool line_load = !route->misses && (v->view.valid || route->phase == APPROACH) && route->phase != PIVOT;
        const bool corner_load = route->phase == PIVOT && !route->misses && route->yaw_goal != 0;
        const bool turn_left = route->turn_dir >= 0;
        const float turn_mix = v->photo_phase == PHOTO_PIVOT ? 1.f
                             : (v->photo_phase == PHOTO_RECOVERY ? .5f : 0.f);
        const ChassisTarget ct = {
            .target_rps = target_rps,
            .accel_rps2 = chassis_clip((target_rps - prev_rps) / sec, -400.f, 500.f),
            .yaw_goal = yaw_goal,
            .yaw_slope = v->photo_yaw_slope,
            .turn_mix = turn_mix,
            .breakaway_left = corner_load ? (turn_left ? 90 : OUTER_BREAKAWAY) : (line_load ? LEFT_BREAKAWAY : 0),
            .breakaway_right = corner_load ? (turn_left ? OUTER_BREAKAWAY : 90) : (line_load ? RIGHT_BREAKAWAY : 0),
        };
        chassis_eso_update(&v->chassis, yaw_goal, v->yaw_cdps, v->photo_phase == PHOTO_PIVOT, sec);
        chassis_allocate(&v->chassis, &ct, mean_rps, v->yaw_cdps, cv, budget, dt, v->duty);
    }
#elif MYGO_UNIFIED_ROUTE
    if (goal[0] || goal[1]) {
        const float sec = 0.001f * (float)(dt > 0 ? dt : 1);
        const float mean_rps = 0.0005f * (float)(v->wheel[0].speed + v->wheel[1].speed);
        const int turning = v->unified_out.phase == UNIFIED_PIVOT || v->unified_out.phase == UNIFIED_ARC;
        chassis_eso_update(&v->chassis, v->unified_out.chassis.yaw_goal, v->yaw_cdps, turning, sec);
        chassis_allocate(&v->chassis, &v->unified_out.chassis, mean_rps, v->yaw_cdps, cv, budget, dt, v->duty);
    }
#else
    if (goal[0] && goal[1])
        course_allocate(&v->course, v->yaw_cdps, cv, budget, dt, v->duty);
#endif
    int demand = v->duty[0] + v->duty[1];
    if (demand > budget) {
        for (int i = 0; i < 2; ++i) {
            v->duty[i] = v->duty[i] * budget / demand;
        }
    }
    /* 按偏航分配与电压限流后实际下发的占空比判定堵转 */
    for (int i = 0; i < 2; ++i) {
        WheelLoop *wheel = &v->wheel[i];
        wheel->duty = v->duty[i];
        wheel->stall_ms = goal[i] >= 400 && wheel->speed < 130 && v->duty[i] >= 140
                          ? previous_stall[i] + dt : 0;
        if (wheel->stall_ms > 700) { stop(v, NO_PROGRESS); return; }
    }
    if (v->fan_ramp_ms < FAN_LEAD_MS) {
        v->fan_ramp_ms = clamp_int(v->fan_ramp_ms + dt, 0, FAN_LEAD_MS);
        v->fan_duty = v->fan_ramp_ms * FAN_RUN_PERMILLE / FAN_LEAD_MS;
    } else {
        int drs = 0;
#if MYGO_UNIFIED_ROUTE
        drs = v->unified_out.drs_eligible;
#elif !MYGO_ROUTE_PLAN_MODE
        drs = course_drs_eligible(&v->course, route);
#endif
        int fan_target = drs ? FAN_DRS_PERMILLE : FAN_RUN_PERMILLE;
        v->fan_duty += clamp_int(fan_target - v->fan_duty, -2 * dt, 2 * dt);
    }
    if (!board_drive_apply(v->duty[0], v->duty[1], v->fan_duty))
        stop(v, board_drive_expired() ? DRIVE_EXPIRED : MOTOR_CLOCK);
}

/* 2/5 ms 周期控制节拍：更新统计间隔、惯导、安全互锁、编码器累计、轮速输出及 CPU1 控制提示 */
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
        if (v->tilt_ms >= TILT_HOLD_MS) { stop(v, TILT_LIMIT); return; }
        if (cv < MIN_BATTERY_CV || cv > MAX_BATTERY_CV) { stop(v, VOLTAGE); return; }
    }
    int delta[2];
    board_encoder_delta(delta);
    v->count[0] += delta[0];
    v->count[1] += delta[1];
#if MYGO_ROUTE_PLAN_MODE
    photo_record_pose(v, checked);
#elif MYGO_UNIFIED_ROUTE
    pose_history_record(&v->unified_poses, checked, lap_odo(v->count[0], v->count[1]),
                        v->route.heading_mdeg, unified_counts_to_mm);
#endif
    update_wheels(v, active, delta, dt, cv, checked);
    publish_control_hint(v);
}

/* ==================== CPU1 视觉采集、双场恢复与邮箱发布 ==================== */

bool vehicle_vision_step(uint32_t now)
{
    ControlHint hint = {0};
    if (!control_hint_read(&hint_mbox, &hint) || !hint.camera_ready) {
        return false;
    }
    VisionWorker *w = &vision_worker;
    if (hint.reset_gen != w->reset_gen) {
        *w = (VisionWorker){0};
        w->reset_gen = hint.reset_gen;
        w->last_vision_ms = now - VISION_INTERVAL_MS;
    }

    uint32_t dt = now - w->last_vision_ms;
    if (!MYGO_CAMERA_CONTINUOUS && dt < VISION_INTERVAL_MS) {
        return false;
    }

    uint32_t take_start = vision_clock();
    uint32_t sequence = 0, completed = 0, observed = 0, uncertainty = 0;
    uint32_t older_observed = 0;
    uint32_t latest_observed = 0, latest_uncertainty = 0, latest_sequence = 0;
    bool has_next = false;
    Pixel *old_pixels = frame, *new_pixels = next_frame;
#if defined(__TASKING__) || defined(MYGO_CAMERA_FIELD_METADATA) || MYGO_CAMERA_CONTINUOUS
    BoardCameraField fields[2] = {0};
#if MYGO_CAMERA_CONTINUOUS
    Pixel *destination = w->previous_in_next ? frame : next_frame;
    bool captured = board_camera_take_fields(destination, NULL, &has_next, fields);
#else
    bool captured = board_camera_take_fields(frame, next_frame, &has_next, fields);
#endif
    if (captured) {
        BoardCameraField latest = fields[has_next ? 1 : 0];
        latest_sequence = sequence = latest.sequence;
        completed = latest.end_ms;
        uint32_t span = latest.end_ms - latest.start_ms;
        latest_observed = latest.start_ms + span / 2u;
        latest_uncertainty = span / 2u;
        const uint32_t older_end = fields[0].end_ms;
        older_observed = fields[0].start_ms + (older_end - fields[0].start_ms) / 2u;
        observed = older_observed;
        uncertainty = (older_end - fields[0].start_ms) / 2u;
#if MYGO_CAMERA_CONTINUOUS
        old_pixels = w->previous_in_next ? next_frame : frame;
        new_pixels = destination;
        has_next = w->last_camera_seq && sequence - w->last_camera_seq == 1u &&
                   sample_is_fresh(w->previous_end, completed, PHOTO_MAX_FIELD_GAP_MS);
        older_observed = has_next ? w->previous_observed : latest_observed;
        if (!has_next) old_pixels = new_pixels;
        observed = latest_observed;
        uncertainty = latest_uncertainty;
#else
        if (has_next && (latest.sequence - fields[0].sequence != 1u ||
                        !sample_is_fresh(older_end, latest.end_ms, PHOTO_MAX_FIELD_GAP_MS))) {
            old_pixels = new_pixels;
            observed = older_observed = latest_observed;
            uncertainty = latest_uncertainty;
            has_next = false;
        }
#endif
    }
#else
    /* Legacy Track Lab provides a timestamp for the batch only. */
    bool captured = board_camera_take(frame, next_frame, &has_next, &sequence, &completed);
    latest_sequence = sequence;
    observed = older_observed = completed;
    latest_observed = completed;
    uncertainty = latest_uncertainty = has_next ? PHOTO_MAX_FIELD_GAP_MS : 0u;
#endif
    uint32_t time_spent = vision_clock() - take_start;

    captured = captured && sequence != 0u &&
               (!w->last_camera_seq || (int32_t)(sequence - w->last_camera_seq) > 0) &&
               sample_is_fresh(completed, board_now_ms(), CAMERA_WAIT_MS);
    if (!captured && dt < VISION_INTERVAL_MS + CAMERA_WAIT_MS) return false;

    (void)control_hint_read(&hint_mbox, &hint);
    int sampled_heading = hint.heading_mdeg;
    w->last_vision_ms = now;

    VisionPacket pkt = {0};
    pkt.captured = captured;
    pkt.completed_ms = completed;
    pkt.observed_ms = observed;
    pkt.support_ms = observed;
    pkt.uncertainty_ms = uncertainty;
    pkt.sampled_heading = sampled_heading;
    pkt.odo = hint.odo;
    pkt.photo_step = hint.photo_step;
    pkt.view = (RouteView){0, 48, 48, -1, -1, -1, 0, 0};

    if (captured) {
        vision_timing.taken++;
        if (time_spent > vision_timing.take_max) vision_timing.take_max = time_spent;
        if (w->last_camera_seq) vision_timing.sequence_gaps += sequence - w->last_camera_seq - 1u;
        const uint32_t ticks_per_ms = vision_timing.stm_ticks_per_ms ? vision_timing.stm_ticks_per_ms : 1u;
        const uint32_t take_ms = time_spent / ticks_per_ms;
        vision_timing.take_hist_ms[take_ms < 32u ? take_ms : 32u]++;
#if MYGO_CAMERA_CONTINUOUS
        w->previous_in_next = new_pixels == next_frame;
        w->previous_observed = latest_observed;
        w->previous_end = completed;
#endif
        if (w->last_camera_seq) pkt.gap_ms = now - w->last_delivery_ms;
        w->last_delivery_ms = now;
        w->last_camera_seq = sequence;
        pkt.cam_sequence = sequence;
        const Pixel *primary = old_pixels, *secondary = new_pixels;
        if ((MYGO_ROUTE_PLAN_MODE || MYGO_UNIFIED_ROUTE || MYGO_CAMERA_CONTINUOUS) && has_next) {
            primary = new_pixels;
            secondary = old_pixels;
            pkt.observed_ms = latest_observed;
            pkt.support_ms = latest_observed;
            pkt.uncertainty_ms = latest_uncertainty;
        }
        const Pixel *exit_pixels = has_next ? new_pixels : old_pixels;
        int thresholds[3];
        int global = vision_frame_thresholds(primary, thresholds);
        if (hint.exit_bend) {
            pkt.exit_stripe = exit_pixels == primary
                ? vision_exit_stripe_thresholds(exit_pixels, hint.exit_near_hint, hint.exit_far_hint, thresholds)
                : vision_exit_stripe(exit_pixels,
                                                hint.exit_near_hint, hint.exit_far_hint);
            pkt.exit_bend = hint.exit_bend;
            pkt.exit_observed_ms = has_next ? latest_observed : older_observed;
            pkt.exit_sequence = has_next ? latest_sequence : sequence;
            pkt.exit_uncertainty_ms = has_next ? latest_uncertainty : uncertainty;
#if !MYGO_ROUTE_PLAN_MODE && !MYGO_UNIFIED_ROUTE
            unsigned lag = hint.sampled_ms - completed;
            if (lag <= CAMERA_WAIT_MS) pkt.sampled_heading -= hint.yaw_cdps * (int)lag / 100;
#endif
        }
        RouteView view = {0, 48, 48, -1, -1, -1, 0, 0};
        int icon = 0;
        int dir = hint.turn_dir < 0 ? -1 : 1;
        int near_exit = hint.corners && hint.age_ms < 2000 &&
                        (hint.phase == STRAIGHT || hint.phase == FINAL_LINE);
        int late = hint.phase == PIVOT && ((hint.heading_mdeg - hint.pivot_start_mdeg) * dir) >= 75000;
        int follow = hint.phase == STRAIGHT || hint.phase == FINAL_LINE;
        int mode = ((hint.phase == PIVOT || near_exit) ? FIND_EXIT : 0) |
                   ((late || follow) ? FIND_COMPONENT : 0) |
                   ((follow && hint.exit_lock_ms > 0) ? FIND_FAR_ONLY : 0);

        /* 1. 主场基础巡线 + Far-to-Near 拟合 + 轮廓/出弯/遮挡分析 */
        view = vision_route_thresholds(primary, (mode & FIND_FAR_ONLY) != 0, thresholds, global, 0);
#if MYGO_ROUTE_PLAN_MODE || MYGO_UNIFIED_ROUTE
        if (hint.phase == STRAIGHT || hint.phase == APPROACH)
            pkt.junction = vision_junction_thresholds(primary, &view, thresholds, PHOTO_PREVIEW_ROW, 0);
#endif
        int paired_edges = 0;
        if (!MYGO_CAMERA_CONTINUOUS || (mode & FIND_EXIT) || !cruise_stripe(view)) {
            vision_timing.heavy_frames++;
            paired_edges = vision_analyse_features(primary, &view, mode, hint.phase != WAIT ? &icon : 0, 0);
        }

        /* 2. 弯道末段发现元件包络时，必须由紧邻下一场图像交叉验证才可晋升为 MATCHING_FIELDS */
        if (paired_edges == OBJECT_GUIDE && late && has_next) {
            RouteView other = {0};
            other.threshold = vision_adaptive_cut(secondary);
            if (vision_component_guide(secondary, &other, 0) &&
                vision_agree_on_guide(view, other)) {
                paired_edges = MATCHING_FIELDS;
                pkt.support_ms = older_observed;
            } else {
                view.valid = 0;
                paired_edges = 0;
            }
        }

        /* 3. 直道丢失常规线时，先尝试基于 650ms / 8500 计数内历史锚点的双场断线/偏边恢复 */
        int odo = hint.odo;
        int advance = odo - w->guide_odo;
        if (follow && !paired_edges &&
            w->guide_tick && now - w->guide_tick <= 650 && advance >= 0 && advance <= 8500) {
            RouteView candidate = view;
            int leaving = w->gap_tick && now - w->gap_tick <= 320 &&
                          odo >= w->gap_odo && odo - w->gap_odo <= RIGHT_COUNTS_PER_REV;
            int proof = vision_recover_guide(primary, &candidate, w->guide_near,
                                             w->guide_far, leaving, 0);
            if (proof && has_next) {
                RouteView other;
                vision_analyse(secondary, &other, 0, 0, 0);
                if (vision_recover_guide(secondary, &other, w->guide_near,
                                         w->guide_far, leaving, 0) == proof &&
                    vision_agree_on_guide(candidate, other)) {
                    view = candidate;
                    pkt.support_ms = older_observed;
                    if (proof == 5 || proof == 6) view.valid = PAIRED_GAP;
                    if (proof == 4) w->edge_fields++;
                    else w->gap_fields++;
                    if (proof == 5) {
                        w->gap_tick = now;
                        w->gap_odo = odo;
                    }
                }
            }
        }

        /* 4. 仍不足以全速直行时，尝试相邻两场无先验配对（贯通茎/断线/上沿列/上沿拟合） */
        if (follow && view.valid != PAIRED_GAP &&
            (view.valid == 2 || !view.valid || view.support < 35) &&
            !hint.preview_row && !paired_edges && view.elbow_y < 0 && has_next) {
            RouteControl hint_route = {0};
            hint_route.preview_row = hint.preview_row;
            hint_route.guide_distance = hint.guide_distance;
            hint_route.guide_heading = hint.guide_heading;
            hint_route.heading_mdeg = hint.heading_mdeg;
            hint_route.unseen_ms = (short)hint.unseen_ms;

            RouteView candidate = view;
            /* The pair helper is chronological: the newer shot supplies the
               final position. Its first-view context must describe the old pixels. */
            if (primary != old_pixels) candidate = route_view(old_pixels);
            int proof = vision_current_pair(old_pixels, new_pixels, &candidate, 0);
            if (proof >= 8 && (!w->guide_tick || !hint.fresh_view_ms ||
                !accept_upper_pair(&w->upper, &hint_route, candidate, proof, w->guide_odo, w->guide_near,
                                   w->guide_far, (int)(now - w->guide_tick), odo,
                                   (int)(now - hint.fresh_view_ms), completed, 1u,
                                   sampled_heading))) {
                proof = 0;
            }
            if (proof) {
                view = candidate;
                pkt.support_ms = older_observed;
            }
            if (proof == 5) {
                view.valid = PAIRED_GAP;
                w->gap_fields++;
                w->gap_tick = now;
                w->gap_odo = odo;
            }
        }

        /* 5. 更新直道锚点历史；对称元件远端窄茎在直道无横臂时提升为 COMPONENT_STEM */
        if (!follow && hint.phase != WAIT) {
            w->guide_tick = 0;
            w->gap_tick = 0;
            w->upper.samples = 0;
        } else if (view.valid == 1 && view.elbow_y < 0 && view.support >= 35) {
            w->guide_tick = now;
            w->guide_odo = odo;
            w->guide_near = view.near_x;
            w->guide_far = view.far_x;
            w->upper.samples = 0;
            w->gap_tick = 0;
        }
        if (follow && paired_edges == OBJECT_GUIDE && view.side_y < 0 && view.support < 35)
            view.valid = COMPONENT_STEM;

        w->frames++;
        if (hint.phase != WAIT)
            observe_icon(&w->icon_log, icon, hint.corners, odo, (int)w->frames);
        pkt.icon = icon;
        pkt.paired_edges = paired_edges;
        pkt.view = view;
    }

    pkt.captured_ms = board_now_ms();
    if (captured) {
        uint32_t elapsed = vision_clock() - take_start - time_spent;
        if (elapsed > vision_timing.vision_max) vision_timing.vision_max = elapsed;
        const uint32_t ticks_per_ms = vision_timing.stm_ticks_per_ms ? vision_timing.stm_ticks_per_ms : 1u;
        const uint32_t work_ms = (elapsed + time_spent) / ticks_per_ms;
        vision_timing.vision_hist_ms[work_ms < 32u ? work_ms : 32u]++;
        vision_timing.published++;
    }
    vision_mailbox_publish(&vision_mbox, &pkt);
    return true;
}

/* ==================== CPU0 视觉邮箱消费与状态机决策 ==================== */

static void consume_vision_mailbox(Vehicle *v, uint32_t now)
{
    VisionPacket pkt = {0};
    bool has_pkt = vision_mailbox_try_take(&vision_mbox, &v->last_mbox_seq, &pkt);
    uint32_t dt = now - v->last_decision;

    if (!has_pkt) {
#if MYGO_DUAL_CORE
        if (dt < VISION_INTERVAL_MS + CAMERA_WAIT_MS) return;
        pkt.captured = false;
        pkt.view = (RouteView){0, 48, 48, -1, -1, -1, 0, 0};
#else
        return;
#endif
    }

    if (pkt.captured && v->frame_sequence &&
        (int32_t)(pkt.cam_sequence - v->frame_sequence) <= 0) return;
    v->last_decision = now;
#if !MYGO_ROUTE_PLAN_MODE && !MYGO_UNIFIED_ROUTE
    v->view = pkt.view;
#endif
    v->route.paired_edges = pkt.paired_edges;
    if (pkt.captured) {
        v->frame_sequence = pkt.cam_sequence;
#if !MYGO_ROUTE_PLAN_MODE && !MYGO_UNIFIED_ROUTE
        if (pkt.exit_bend) {
            v->course.exit_observation = (CourseExitObservation){
                pkt.exit_stripe, pkt.cam_sequence, pkt.completed_ms, pkt.exit_bend, pkt.sampled_heading
            };
        }
#endif
        v->frames++;
    }

    int cv = board_battery_cv();
    uint32_t decide_now = board_now_ms();
    bool pkt_fresh = pkt.captured && sample_is_fresh(pkt.completed_ms, decide_now, CAMERA_WAIT_MS + 40u);
    bool usable = pkt_fresh && (v->route.phase != WAIT || imu_ready(v, decide_now));
#if MYGO_ROUTE_PLAN_MODE || MYGO_UNIFIED_ROUTE
    bool view_fresh = usable && sample_is_fresh(pkt.support_ms, decide_now, PHOTO_MAX_OBSERVATION_MS) &&
                      sample_is_fresh(pkt.observed_ms, decide_now, PHOTO_MAX_OBSERVATION_MS);
    v->view = view_fresh ? pkt.view : (RouteView){0, 48, 48, -1, -1, -1, 0, 0};
#endif
#if MYGO_ROUTE_PLAN_MODE
    if (view_fresh) v->photo_view_ms = pkt.support_ms;
#endif
    int was_wait = v->route.phase == WAIT;
    if (was_wait)
        route_decide_timed(&v->route, v->view, usable, board_key_pressed(), cv,
                       dt > 10000 ? 10000 : (int)dt, v->count[0], v->count[1],
                       v->duty[0] >= 140 || v->duty[1] >= 140,
                       (int)(decide_now - v->fresh_view_ms));
#if MYGO_ROUTE_PLAN_MODE
    if (usable && sample_is_fresh(pkt.support_ms, decide_now, PHOTO_MAX_OBSERVATION_MS)) {
        v->photo_view = pkt.view;
        v->photo_view_ms = pkt.support_ms;
        if (v->photo_view.valid && v->photo_phase != PHOTO_PIVOT && v->photo_phase != PHOTO_RECOVERY)
            v->photo_line_ms = pkt.support_ms;
    }
    if (pkt_fresh && pkt.gap_ms) {
        /* Rise on a late delivery and decay gradually as the cadence recovers. */
        const uint32_t decayed = v->photo_gap_ms - v->photo_gap_ms / 8u;
        v->photo_gap_ms = pkt.gap_ms > decayed ? pkt.gap_ms : decayed;
        v->photo_uncertainty_ms = pkt.uncertainty_ms;
        const uint32_t age = decide_now - pkt.observed_ms;
        if (age <= PHOTO_MAX_OBSERVATION_MS) v->photo_uncertainty_ms += age;
    }
    v->photo_ports = pkt.junction.ports;
    v->photo_junction_row = pkt.junction.cy;
    if (was_wait && v->route.phase == STRAIGHT) {
        v->photo_start_ms = v->photo_line_ms = decide_now;
        route_plan_init(&v->plan, MYGO_NUMBERED_PHOTO_PLAN, 23,
                        lap_odo(v->count[0], v->count[1]), v->route.heading_mdeg);
    } else if (usable && v->route.phase > WAIT && v->route.phase < PARKED) {
        photo_accept_vision(v, &pkt, decide_now);
    }
#elif MYGO_UNIFIED_ROUTE
    if (usable && sample_is_fresh(pkt.support_ms, decide_now, PHOTO_MAX_OBSERVATION_MS)) {
        v->unified_view = pkt.view;
        v->unified_view_ms = pkt.support_ms;
    }
    if (pkt_fresh && pkt.gap_ms) {
        const uint32_t decayed = v->unified_gap_ms - v->unified_gap_ms / 8u;
        v->unified_gap_ms = pkt.gap_ms > decayed ? pkt.gap_ms : decayed;
        v->unified_uncertainty_ms = pkt.uncertainty_ms;
        const uint32_t age = decide_now - pkt.observed_ms;
        if (age <= PHOTO_MAX_OBSERVATION_MS) v->unified_uncertainty_ms += age;
    }
    if (was_wait && v->route.phase == STRAIGHT) {
        unified_load_or_init_route(v, lap_odo(v->count[0], v->count[1]),
                                   v->route.heading_mdeg, decide_now);
    } else if (usable && v->route.phase > WAIT && v->route.phase < PARKED) {
        unified_accept_vision(v, &pkt, decide_now);
    }
#endif
    if (usable && v->view.valid && !v->route.misses &&
        (v->route.phase == STRAIGHT || v->route.phase == FINAL_LINE))
        v->route.guide_heading = pkt.sampled_heading;
    if (pkt_fresh) {
        v->fresh_view_ms = pkt.completed_ms;
        uint32_t age = decide_now - pkt.observed_ms;
        if (age > vision_timing.control_age_max_ms) vision_timing.control_age_max_ms = age;
        vision_timing.control_age_hist_ms[age < 32u ? age : 32u]++;
        vision_timing.consumed++;
    }

    if (v->route.phase >= PARKED) {
        board_drive_cut();
        v->duty[0] = v->duty[1] = v->fan_duty = 0;
        v->target[0] = v->target[1] = 0;
        cpu0_shutdown = 1u;
        MYGO_DSYNC();
    } else if (!v->route.left_command && !v->route.right_command) {
        board_wheels_off();
        v->duty[0] = v->duty[1] = 0;
    }
    publish_control_hint(v);
    record_trace(v, board_now_ms(), cv);
}

/* 兼容旧单核调度/单元测试接口：单核下同步驱动一步 CPU1 视觉并消费邮箱，双核下直接非阻塞消费 */
static void vision_tick(Vehicle *v, uint32_t now)
{
#if !MYGO_DUAL_CORE
    if (!v->reset_gen) {
        v->reset_gen = global_reset_gen++;
        if (!global_reset_gen) global_reset_gen = 1u;
        v->last_mbox_seq = vision_mbox.published_seq;
    }
    publish_control_hint(v);
    (void)vehicle_vision_step(now);
#endif
    consume_vision_mailbox(v, now);
}

/* ==================== 双核应用初始化与主循环 ==================== */

void vehicle_vision_run(void)
{
    while (!cpu0_init_done) {
        MYGO_DSYNC();
    }
    while (!cpu0_shutdown) {
        (void)vehicle_vision_step(board_now_ms());
        MYGO_DSYNC();
    }
}

void vehicle_app_run(void)
{
    Vehicle *v = &vehicle;
    if (!v->reset_gen) {
        v->reset_gen = global_reset_gen++;
        if (!global_reset_gen) global_reset_gen = 1u;
    }
#ifdef __TASKING__
    vision_timing.stm_ticks_per_ms = (uint32_t)(IfxStm_getFrequency(&MODULE_STM1) / 1000.f);
#endif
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
    uint32_t last_display_ms = now;
    v->last_tick = v->last_decision = now;
    v->next_tick = now + WHEEL_PERIOD_MS;
    publish_control_hint(v);
    cpu0_init_done = 1u;
    MYGO_DSYNC();

    while (v->route.phase < PARKED) {
#ifdef __TASKING__
        board_fan_service();
#endif
        now = board_now_ms();
        if ((int32_t)(now - v->next_tick) >= 0) control_tick(v, now);
        if (v->route.phase < PARKED) vision_tick(v, board_now_ms());
        if (v->route.phase == WAIT && now - last_display_ms >= 500u) {
            refresh_monitor(v, "Waiting for S3  ", (uint8_t)((now / 2500u) & 1u), now);
            last_display_ms = now;
        }
    }
    cpu0_shutdown = 1u;
    MYGO_DSYNC();
    board_drive_cut();
    const char *end_status = v->route.phase == PARKED ? "Parked          " : "Fault           ";
    uint32_t end_ms = board_now_ms();
    uint8_t display_page = 0u;
    refresh_monitor(v, end_status, display_page, end_ms);
    last_display_ms = end_ms;
    for (;;) {
        uint32_t idle_now = board_now_ms();
        if (idle_now - last_display_ms >= 3000u) {
            display_page ^= 1u;
            refresh_monitor(v, end_status, display_page, idle_now);
            last_display_ms = idle_now;
        }
    }
}
