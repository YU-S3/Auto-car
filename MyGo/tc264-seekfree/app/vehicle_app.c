/**
 * @file vehicle_app.c
 * @brief 双核协同整车调度器：CPU0 2/5 ms 惯导/轮速/照片路线闭环 + CPU1 视觉采集/路口/出弯提取 + 无锁邮箱。
 *
 * 数据流（双核解耦）：
 *   - CPU1 (vehicle_vision_run / step)：board_camera -> vision / vision_features -> VisionMailbox
 *   - CPU0 (vehicle_app_run / control_tick)：IMU / Encoder -> ControlHintMailbox / route_plan -> chassis_tracking -> wheel_servo -> board_drive
 * 并发与安全：
 *   - frame[11.5KB]、next_frame[11.5KB] 与 VisionWorker 独占 cpu1_dsram，彻底零抢占 CPU0 实时控制环；
 *   - 执行器输出、状态机 Vehicle.route 与硬件看门狗仅由 CPU0 独占写入；
 *   - 通过 MYGO_DUAL_CORE 编译开关使主机单线程测试与真实双核共用同一套无锁 Ping-Pong 邮箱路径。
 */
#include "vehicle_app.h"
#include "ipc_mailbox.h"

#include "../board/board.h"
#include "../board/drive_output.h"
#include "../control/common/course_dynamics.h"
#include "../control/common/outer_lap_params.h"
#include "../control/common/vehicle_model.h"
#include "../control/vision/icon_log.h"
#include "../control/vision/vision.h"
#include "../control/vision/vision_features.h"
#include "../control/planning/outer_lap.h"
#include "../control/planning/pose_history.h"
#include "../control/planning/route_plan.h"
#include "../control/planning/speed_profile.h"
#include "../control/motion/chassis_tracking.h"
#include "../control/motion/wheel_servo.h"
#include "../control/motion/wheel_speed.h"

#include <math.h>
#ifdef __TASKING__
#include "IfxStm.h"
#endif

#ifndef MYGO_ENABLE_PRIOR_SPEED
#define MYGO_ENABLE_PRIOR_SPEED MYGO_ENABLE_SURVEY_SPRINT
#endif

#ifndef MYGO_ALLOW_REVERSE_WHEEL
#define MYGO_ALLOW_REVERSE_WHEEL 1
#endif

#ifndef MYGO_ENABLE_DRS
#define MYGO_ENABLE_DRS 0
#endif

#ifndef MYGO_FAN_DRS_PERMILLE
#define MYGO_FAN_DRS_PERMILLE 350
#endif

#ifndef MYGO_FAN_CORNER_PERMILLE
#define MYGO_FAN_CORNER_PERMILLE MYGO_FAN_PERMILLE
#endif

#ifndef MYGO_OBSERVE_WINDOW_MM
#define MYGO_OBSERVE_WINDOW_MM (MYGO_ENABLE_SURVEY_SPRINT ? 180 : 500)
#endif

#ifndef MYGO_LINE_GLITCH_GRACE_MS
#define MYGO_LINE_GLITCH_GRACE_MS 120
#endif

_Static_assert(MYGO_FAN_DRS_PERMILLE >= 350 && MYGO_FAN_DRS_PERMILLE <= 750, "DRS fan range");
_Static_assert(MYGO_FAN_CORNER_PERMILLE >= 350 && MYGO_FAN_CORNER_PERMILLE <= 750, "corner fan range");

enum {
    VISION_INTERVAL_MS = MYGO_VISION_INTERVAL_MS, /* 视觉决策最小间隔 (ms)：低速 55 ms / 高速 12 ms */
    PHOTO_MAX_OBSERVATION_MS = 175,               /* 照片观测最大可信延迟上限 (ms) */
    PHOTO_MAX_FIELD_GAP_MS = 35,                  /* 连续双场滑动配对允许的最大场间间隔 (ms) */
    CAMERA_WAIT_MS = 100,                         /* 等待单次采图完成的超时容限 (ms) */
    IMU_MAX_AGE_MS = 35,                         /* IMU 数据新鲜度上限 (ms) */
    VIEW_MAX_AGE_MS = 450,                        /* 轮组驱动期间允许的最长视觉滞后 (ms)，超时触发 DRIVE_EXPIRED */
    FAN_RUN_PERMILLE = MYGO_FAN_PERMILLE,         /* 负压风机目标占空比 (默认 350‰) */
    FAN_LEAD_MS = 450,                            /* 发车时风机先行爬坡时间 (ms)，未满前禁止轮组出力 */
    MIN_BATTERY_CV = 720,                         /* 最低允许电池电压 7.20 V */
    MAX_BATTERY_CV = 1260,                        /* 最高允许电池电压 12.60 V */
    TILT_MIN_PROJ_MG = 650,                       /* 沿标定重力方向最小加速度投影阈值 (~49.5° 倾角) */
    TILT_HOLD_MS = 120,                           /* 姿态倾仰/翘头保护连续触发时长阈值 (ms) */
    TRACE_CAPACITY = 40                           /* 调试诊断环形缓冲深度 */
};

_Static_assert((int)BOARD_FRAME_WIDTH == (int)WIDTH &&
               (int)BOARD_FRAME_HEIGHT == (int)HEIGHT, "Camera grid mismatch");

/* ==================== 整车运行时状态、视觉从核状态与 RAM 分配 ==================== */

typedef struct {
    RouteControl route;
    RoutePlanState plan;
    ChassisTracker chassis;
    WheelServoState servo;
    WheelDirection wheel_dir[2];
    int heading_remainder;
    RouteView view;
    WheelLoop wheel[2];
    int count[2];              /* 左右轮累计编码器里程（前进为正） */
    float powered_odo_correction; /* 负压地面滑移对归一化里程的累计修正 (counts) */
    int duty[2];               /* 左右轮当前输出占空比 (‰) */
    int target[2];             /* 上一控制周期经整形后的轮速目标 (mrps) */
    int gravity_mg[3];         /* 静置阶段标定的三轴重力投影向量 (mg) */
    int bias_samples, quiet_samples, bias_sum, bias, yaw_cdps, filtered_yaw, raw_gyro_z;
    int fan_ramp_ms, fan_duty, fan_target;
    int tilt_ms;               /* 持续倾仰/翘头累计时长 (ms) */
    PoseHistory photo_poses;   /* 128 槽时间戳位姿环（供相机曝光时刻位置对齐） */
    RouteView photo_view;      /* 最近有效直道巡线视图 */
    bool have_lane_fit;
    uint32_t lane_capture_ms;
    int lane_capture_heading;
    float lane_tangent_rad, lane_offset_m;
#if MYGO_ENABLE_SURVEY_SPRINT
    float lane_point_x_mm, lane_point_y_mm;
#endif
    uint32_t photo_start_ms, photo_view_ms, photo_line_ms, photo_gap_ms, photo_uncertainty_ms;
    uint32_t photo_step_since_ms;
    enum RoutePhotoPhase photo_phase;
    enum RoutePhotoReason photo_reason;
    int photo_mean, photo_yaw_ref, photo_ports, photo_junction_row;
    int photo_exit_confirmations, photo_exit_step, photo_exit_near, photo_exit_far;
    uint32_t last_tick, next_tick, last_decision, imu_ms, fresh_view_ms, frame_sequence, frames;
    uint32_t last_mbox_seq, reset_gen;
    uint32_t missed_slots, max_tick_gap_ms;
    bool imu_seen, camera_ready;
} Vehicle;

typedef struct {
    UpperHistory upper;        /* 双场上沿拟合连续性历史（CPU1 私有） */
    IconLog icon_log;          /* 印刷元件里程去重日志（CPU1 私有，不参与控制） */
    uint32_t last_vision_ms, last_camera_seq, guide_tick, gap_tick, frames, reset_gen;
    int guide_odo, guide_near, guide_far, gap_odo;
    unsigned edge_fields, gap_fields;
    uint32_t last_delivery_ms;
    int previous_step;
#if MYGO_CAMERA_CONTINUOUS
    uint32_t previous_observed, previous_end;
    bool previous_in_next;
#endif
} VisionWorker;

typedef struct {
    uint32_t ms, frame, tick_gap_ms, missed_slots;
    int phase, fault, corners, near_x, far_x, left, right, yaw_cdps, battery_cv;
    int photo_phase, photo_reason, photo_mean, photo_yaw_ref, photo_ports, photo_junction_row;
} VehicleTrace;

enum { CONTROL_TRACE_CAPACITY = 128 };
typedef struct {
    uint32_t ms;
    int16_t dt_ms, battery_cv, duty[2];
    int32_t raw_gyro_z, target[2], speed[2];
    uint8_t step, phase, reason, fault, imu_valid;
} ControlTrace;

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
static volatile ControlTrace control_trace[CONTROL_TRACE_CAPACITY];
static volatile uint32_t control_trace_count;
static volatile bool control_trace_frozen;
/* 停车或故障后供调试器回读：耗时字段在 TC264 目标上为 STM 计数值，在主机模拟上为虚拟毫秒 */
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
static Pixel frame[BOARD_FRAME_BYTES];
static Pixel next_frame[BOARD_FRAME_BYTES];
static VisionWorker vision_worker;
#ifdef __TASKING__
#pragma section all restore
#endif

static uint32_t vision_clock(void)
{
#ifdef __TASKING__
    return MODULE_STM1.TIM0.U;
#else
    return board_now_ms();
#endif
}

static int abs_int(int x) { return x < 0 ? -x : x; }
static int clamp_int(int x, int lo, int hi) { return x < lo ? lo : x > hi ? hi : x; }
static int vehicle_odo(const Vehicle *v)
{
    return vehicle_model_route_odo(v->count[0], v->count[1]) +
           (int)lroundf(v->powered_odo_correction);
}

/* 向调试环形缓冲写入一帧控制与视觉快照（仅在 CPU0 上调用） */
static void record_trace(const Vehicle *v, uint32_t now, int battery_cv)
{
    const uint32_t slot = trace_count;
    trace[slot % TRACE_CAPACITY] = (VehicleTrace){
        now, v->frame_sequence, v->max_tick_gap_ms, v->missed_slots,
        v->route.phase, v->route.fault, v->route.corners, v->view.near_x, v->view.far_x,
        v->wheel[0].speed, v->wheel[1].speed, v->filtered_yaw, battery_cv,
        v->photo_phase, v->photo_reason, v->photo_mean, v->photo_yaw_ref,
        v->photo_ports, v->photo_junction_row
    };
    trace_count = slot + 1;
}

static void record_control_trace(const Vehicle *v, uint32_t now, int dt, int cv, bool imu_valid)
{
    if (control_trace_frozen) return;
    const uint32_t index = control_trace_count;
    control_trace[index % CONTROL_TRACE_CAPACITY] = (ControlTrace){
        .ms = now, .dt_ms = (int16_t)dt, .battery_cv = (int16_t)cv,
        .raw_gyro_z = v->raw_gyro_z, .duty = {(int16_t)v->duty[0], (int16_t)v->duty[1]},
        .target = {v->target[0], v->target[1]}, .speed = {v->wheel[0].speed, v->wheel[1].speed},
        .step = (uint8_t)v->plan.step_idx, .phase = (uint8_t)v->photo_phase,
        .reason = (uint8_t)v->photo_reason, .fault = (uint8_t)v->route.fault, .imu_valid = imu_valid,
    };
    control_trace_count = index + 1u;
    if (v->route.phase >= PARKED) control_trace_frozen = true;
}

/* 发布 CPU0 最新控制提示至无锁邮箱，供 CPU1 选择搜索区域与出口走廊 */
static void publish_control_hint(const Vehicle *v)
{
    ControlHint hint = {
        v->route.phase,
        v->route.corners,
        v->route.age_ms,
        v->route.heading_mdeg,
        v->route.pivot_start_mdeg,
        vehicle_odo(v),
        v->route.exit_lock_ms,
        v->route.guide_distance,
        v->route.guide_heading,
        v->route.unseen_ms,
        v->route.turn_dir,
        v->fresh_view_ms,
        v->reset_gen,
        v->camera_ready,
        v->photo_exit_step, v->photo_exit_near, v->photo_exit_far,
        v->yaw_cdps, v->last_tick,
        v->plan.step_idx, v->photo_phase
    };
    control_hint_publish(&hint_mbox, &hint);
}

/* 紧急/终态停机：锁存故障码、硬件切断 PWM 与风机、通知 CPU1 退出并记录最后一条诊断帧 */
static void stop(Vehicle *v, enum Fault fault)
{
    trip(&v->route, fault);
    board_drive_cut();
    v->duty[0] = v->duty[1] = v->fan_duty = 0;
    v->target[0] = v->target[1] = 0;
    chassis_tracking_reset(&v->chassis);
    wheel_servo_reset(&v->servo);
    v->fan_ramp_ms = 0;
    cpu0_shutdown = 1u;
    MYGO_DSYNC();
    publish_control_hint(v);
    record_trace(v, board_now_ms(), board_battery_cv());
}

/* ==================== 2/5 ms 惯导采样与航向积分 ==================== */

/* 读取 IMU 六轴数据：WAIT 静置期自适应标定重力矢量与竖直轴陀螺零偏；运行期梯形积分更新航向角 */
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
    v->raw_gyro_z = gyro_cdps[2];
    int yaw = vertical - v->bias;
    uint32_t elapsed = now - v->imu_ms;
    if (active && v->imu_seen && elapsed <= IMU_MAX_AGE_MS) {
        int numerator = (v->yaw_cdps + yaw) * (int)elapsed + v->heading_remainder;
        v->route.heading_mdeg += numerator / 200;
        v->heading_remainder = numerator % 200;
        if (v->gravity_mg[0] || v->gravity_mg[1] || v->gravity_mg[2]) {
            v->tilt_ms = proj_mg < TILT_MIN_PROJ_MG ? v->tilt_ms + (int)elapsed : 0;
        }
    } else {
        v->tilt_ms = 0;
        v->heading_remainder = 0;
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

/* ==================== 照片路线位姿对齐、直道循线与弯口制动控制 ==================== */

/* 记录当前控制周期位姿样本至 128 槽位姿环 */
static void photo_record_pose(Vehicle *v, uint32_t now)
{
    pose_history_record(&v->photo_poses, now, vehicle_odo(v),
                        v->route.heading_mdeg, 1000.f * vehicle_model_metres_per_count(1));
}

/* 查询指定观测时刻的车体位姿插值 */
static bool photo_pose_at(const Vehicle *v, uint32_t ms, PoseSample *out)
{
    return pose_history_at(&v->photo_poses, ms, WHEEL_PERIOD_MS, out);
}

/* 将图像某行像素横坐标换算为车体左侧横向偏距 (mm) */
static float photo_left_mm(int row, int x)
{
    return (STRAIGHT_CENTRE_X - x) * (float)TRACK_LINE_WIDTH_MM / vision_expected_width(row);
}

/* 根据近端 (y=98) 与远端 (y=58) 白线横坐标估算当前视觉切线相对车体的偏角 (mdeg) */
static int photo_tangent(int near, int far)
{
    return pose_mdeg(atan2f(photo_left_mm(58, far) - photo_left_mm(98, near),
                            (float)(vision_ground_range_mm(58) - vision_ground_range_mm(98))));
}

static void photo_measure_junction(RoutePhotoObservation *obs, const PoseSample *pose, JunctionView junction)
{
    obs->junction = junction;
    obs->junction_range_mm = 0;
    obs->junction_strong = 0;
    obs->junction_x_mm = 0.f;
    obs->junction_y_mm = 0.f;
    if (junction.detected && junction.cy >= 0 && junction.cy < HEIGHT) {
        obs->junction_range_mm = vision_ground_range_mm(junction.cy);
        obs->junction_strong = junction.cy >= (int)lroundf(24.f) && junction.confidence >= 75;
        if (pose && obs->junction_range_mm > 0) {
            const float theta = pose_radians(pose_wrap_mdeg(pose->heading_mdeg));
            const float left = photo_left_mm(junction.cy, junction.cx);
            obs->junction_x_mm = pose->x_mm + obs->junction_range_mm * cosf(theta) - left * sinf(theta);
            obs->junction_y_mm = pose->y_mm + obs->junction_range_mm * sinf(theta) + left * cosf(theta);
        }
    }
}

/* 接收 CPU1 视觉观测：按拍摄时刻插值车体位姿，换算路口距与出弯走廊偏移后提交照片规划器 */
static void photo_accept_vision(Vehicle *v, const VisionPacket *pkt, uint32_t now)
{
    const float active_fan = .001f * (v->fan_duty >= 350 ? v->fan_duty : FAN_RUN_PERMILLE);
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
        .junction_error_mm = PHOTO_RANGE_ERROR_MM,
    };
    photo_measure_junction(&obs, &pose, pkt->junction);
    const RouteStep *step = route_plan_current(&v->plan);
    int best = route_plan_photo_candidate_priority(&v->plan, &obs);
    int best_match = route_plan_photo_junction_matches(step, &obs);
    bool ambiguous = false;
    for (int i = 0; i < pkt->junctions.count && i < JUNCTION_CANDIDATE_MAX; ++i) {
        RoutePhotoObservation option = obs;
#if MYGO_ENABLE_SURVEY_SPRINT
        const JunctionCandidate *candidate = &pkt->junctions.candidates[i];
        JunctionView junction = candidate->junction;
        if (step && step->action == ROUTE_STRAIGHT &&
            v->plan.photo.corner_frames && pkt->view.valid == 1 && pkt->view.support >= 36 &&
            (candidate->raw_ports & PORT_UP) && !(junction.clear_ports & PORT_UP)) {
            junction.ports |= PORT_UP;
        }
        photo_measure_junction(&option, &pose, junction);
        if (step && step->action == ROUTE_STRAIGHT && junction.confidence == 100 &&
            (junction.ports & (PORT_DOWN | PORT_UP)) == (PORT_DOWN | PORT_UP))
            option.junction_strong = 1;
        if (junction.ports != candidate->junction.ports &&
            route_plan_photo_candidate_priority(&v->plan, &option) < 2)
            photo_measure_junction(&option, &pose, candidate->junction);
#else
        photo_measure_junction(&option, &pose, pkt->junctions.candidates[i].junction);
#endif
        const int priority = route_plan_photo_candidate_priority(&v->plan, &option);
        const int match = route_plan_photo_junction_matches(step, &option);
        if (priority > best || (priority == best && priority > 0 && match > best_match)) {
            obs = option;
            best = priority;
            best_match = match;
            ambiguous = false;
        } else if (priority == 1 && best == 1 && match && best_match &&
                   abs_int(obs.junction_range_mm - option.junction_range_mm) >
                       obs.junction_error_mm + option.junction_error_mm) {
            ambiguous = true;
        }
    }
    if (ambiguous) photo_measure_junction(&obs, &pose, (JunctionView){.cx = -1, .cy = -1});
    v->photo_ports = obs.junction.ports;
    v->photo_junction_row = obs.junction.cy;
    PoseSample exit_pose;
    if (pkt->exit_bend == v->plan.step_idx + 1 && pkt->exit_sequence == obs.frame_seq &&
        v->plan.photo.corner_frames && v->plan.photo.corner_frame_seq &&
        pkt->exit_stripe.far_support &&
        sample_is_fresh(pkt->exit_observed_ms, now, PHOTO_MAX_OBSERVATION_MS) &&
        photo_pose_at(v, pkt->exit_observed_ms, &exit_pose)) {
        const int tangent = photo_tangent(pkt->exit_stripe.near_x, pkt->exit_stripe.far_x);
        const int heading = pose_wrap_mdeg(exit_pose.heading_mdeg + tangent);
        const float direction = pose_radians(pose_wrap_mdeg(v->plan.photo.exit_heading_mdeg));
        const float theta = pose_radians(pose_wrap_mdeg(v->plan.photo.exit_heading_mdeg - exit_pose.heading_mdeg));
        const float dx = exit_pose.x_mm - v->plan.photo.corner_x_mm;
        const float dy = exit_pose.y_mm - v->plan.photo.corner_y_mm;
        const float across = dx * sinf(direction) - dy * cosf(direction);
        const float denom = cosf(theta);
        const float far_offset = denom > .80f
            ? (across + vision_ground_range_mm(58) * sinf(theta)) / denom : 1000.f;
        if (abs_int(pose_wrap_mdeg(heading - v->plan.photo.exit_heading_mdeg)) <= 15000 &&
            fabsf(photo_left_mm(58, pkt->exit_stripe.far_x) - far_offset) <= 45.f) {
            obs.exit_far = 1;
            obs.uncertainty_ms = pkt->exit_uncertainty_ms;
            obs.exit_near = pkt->exit_stripe.near_support > 0;
            obs.exit_heading_mdeg = heading;
            const float speed = fmaxf(.35f, v->chassis.shaped_mean_mps);
            const float angle = pose_radians(pose_wrap_mdeg(heading - v->route.heading_mdeg));
            const float far_left = .001f * photo_left_mm(58, pkt->exit_stripe.far_x);
            obs.exit_yaw_ref_mdeg_s = pose_mdeg(vm_line_yaw_at(speed, far_left, angle,
                                                            .001f * vision_ground_range_mm(58), active_fan));
        }
    }
    /* 出弯恢复阶段用完整近远直线 fit 作为第二出弯确认源（要求同帧曝光且支撑 >= 36） */
    if (!obs.exit_far && v->photo_phase == PHOTO_RECOVERY && pkt->view.valid == 1 &&
        pkt->view.support >= 36 && pkt->support_ms == pkt->observed_ms &&
        v->plan.photo.corner_frames && v->plan.photo.corner_frame_seq) {
        const int tangent = photo_tangent(pkt->view.near_x, pkt->view.far_x);
        const int axis = pose_wrap_mdeg(pose.heading_mdeg + tangent);
        const int exit_hdg = v->plan.photo.exit_heading_mdeg;
        const float dx = pose.x_mm - v->plan.photo.corner_x_mm;
        const float dy = pose.y_mm - v->plan.photo.corner_y_mm;
        const float cross = dx * sinf(pose_radians(exit_hdg)) - dy * cosf(pose_radians(exit_hdg));
        const float angle = pose_radians(pose_wrap_mdeg(exit_hdg - pose.heading_mdeg));
        const float near_range = vision_ground_range_mm(98);
        const float near_left = photo_left_mm(98, pkt->view.near_x);
        const float projected = cross + near_range * sinf(angle);
        if (abs_int(pose_wrap_mdeg(exit_hdg - axis)) <= 12000 &&
            abs_int(pose_wrap_mdeg(exit_hdg - pose.heading_mdeg)) <= 12000 &&
            fabsf(near_left * cosf(angle) - projected) <= TRACK_LINE_WIDTH_MM * 3.f) {
            obs.exit_far = obs.exit_near = 1;
            obs.exit_heading_mdeg = axis;
            obs.exit_yaw_ref_mdeg_s = pose_mdeg(vm_line_yaw_at(v->chassis.shaped_mean_mps, .001f * near_left,
                pose_radians(pose_wrap_mdeg(axis - v->route.heading_mdeg)), .001f * near_range, active_fan));
        }
    }
    route_plan_submit_photo(&v->plan, &obs);
}

/* 计算当前车体相对已确认弯心的沿出口切向位移与横向偏距 (mm) */
static bool photo_corner_vector(const Vehicle *v, float *along, float *across)
{
    if (!v->plan.photo.corner_frames || !v->plan.photo.corner_frame_seq) return false;
    const float forward = pose_radians(pose_wrap_mdeg(v->plan.photo.exit_heading_mdeg));
    const float dx = v->photo_poses.x_mm - v->plan.photo.corner_x_mm;
    const float dy = v->photo_poses.y_mm - v->plan.photo.corner_y_mm;
    *along = dx * cosf(forward) + dy * sinf(forward);
    *across = dx * sinf(forward) - dy * cosf(forward);
    return true;
}

/* 根据出口惯导与弯心横偏投影 CPU1 应搜索的远近出口白线列位置 */
static void photo_exit_hint(Vehicle *v, bool looking, bool anchored, float across)
{
    v->photo_exit_step = 0;
    const int err = pose_wrap_mdeg(v->plan.photo.exit_heading_mdeg - v->route.heading_mdeg);
    if (!looking || !anchored || abs_int(err) > 24000 || fabsf(across) > 180.f) return;
    const float direction = pose_radians(err);
    const float slope = tanf(direction);
    const float offset = across / cosf(direction);
    v->photo_exit_near = STRAIGHT_CENTRE_X - (int)lroundf((offset + vision_ground_range_mm(98) * slope) *
                                                         vision_expected_width(98) / TRACK_LINE_WIDTH_MM);
    v->photo_exit_far = STRAIGHT_CENTRE_X - (int)lroundf((offset + vision_ground_range_mm(58) * slope) *
                                                        vision_expected_width(58) / TRACK_LINE_WIDTH_MM);
    if (v->photo_exit_far >= -8 && v->photo_exit_far < WIDTH + 8) v->photo_exit_step = v->plan.step_idx + 1;
}

/* 按曝光时刻插值车体航向补偿旧图像切角并按地速做纯粹纯跟踪；帧间绝不求导 */
static int photo_line_ref(Vehicle *v, bool valid, float speed)
{
    const int heading_error = pose_wrap_mdeg(v->route.std_heading_mdeg - v->route.heading_mdeg);
    if (!valid || v->photo_phase == PHOTO_PIVOT || v->photo_phase == PHOTO_RECOVERY)
        return clamp_int(3 * heading_error, -55000, 55000);
    if (!v->have_lane_fit || v->lane_capture_ms != v->photo_view_ms) {
#if MYGO_ENABLE_SURVEY_SPRINT
        PoseSample shot;
        if (!photo_pose_at(v, v->photo_view_ms, &shot)) {
            shot.heading_mdeg = v->route.heading_mdeg;
            shot.x_mm = v->photo_poses.x_mm;
            shot.y_mm = v->photo_poses.y_mm;
        }
        v->lane_capture_heading = shot.heading_mdeg;
        v->lane_tangent_rad = pose_radians(photo_tangent(v->photo_view.near_x, v->photo_view.far_x));
        const float heading = pose_radians(pose_wrap_mdeg(shot.heading_mdeg));
        const float near_left = photo_left_mm(98, v->photo_view.near_x);
        const float near_range = vision_ground_range_mm(98);
        v->lane_point_x_mm = shot.x_mm + near_range * cosf(heading) - near_left * sinf(heading);
        v->lane_point_y_mm = shot.y_mm + near_range * sinf(heading) + near_left * cosf(heading);
#else
        PoseSample shot;
        v->lane_capture_heading = photo_pose_at(v, v->photo_view_ms, &shot)
            ? shot.heading_mdeg : v->route.heading_mdeg;
        v->lane_tangent_rad = pose_radians(photo_tangent(v->photo_view.near_x, v->photo_view.far_x));
        v->lane_offset_m = .001f * photo_left_mm(98, v->photo_view.near_x);
#endif
        v->lane_capture_ms = v->photo_view_ms;
        v->have_lane_fit = true;
    }
    float tangent = v->lane_tangent_rad + pose_radians(pose_wrap_mdeg(v->lane_capture_heading - v->route.heading_mdeg));
    const float heading = pose_radians(heading_error);
    tangent = heading + vm_bound(tangent - heading, -.25f, .25f) * .75f;
    const float active_fan = .001f * (v->fan_duty >= 350 ? v->fan_duty : FAN_RUN_PERMILLE);
#if MYGO_ENABLE_SURVEY_SPRINT
    const float axis = pose_radians(pose_wrap_mdeg(v->route.heading_mdeg)) + tangent;
    const float dx = v->lane_point_x_mm - v->photo_poses.x_mm;
    const float dy = v->lane_point_y_mm - v->photo_poses.y_mm;
    v->lane_offset_m = .001f * (dy * cosf(axis) - dx * sinf(axis));
    return pose_mdeg(vm_line_yaw_at(speed, v->lane_offset_m, tangent, 0.f, active_fan));
#else
    return pose_mdeg(vm_line_yaw_at(speed, v->lane_offset_m, tangent, .001f * vision_ground_range_mm(98), active_fan));
#endif
}

/* 单向动力学车速整形与左右轮目标分配：严格隔离于下游编码器/PWM 限幅 */
static void photo_wheel_targets(Vehicle *v, int mean_mm_s, int yaw_ref,
                                int actual_yaw, int dt, int goal[2])
{
    if (mean_mm_s <= 0) {
        goal[0] = goal[1] = 0;
        chassis_tracking_reset(&v->chassis);
        return;
    }
    const float wheel_max = fminf(vehicle_model_wheel_mps(0, MAX_WHEEL_SPEED),
                                  vehicle_model_wheel_mps(1, MAX_WHEEL_SPEED));
#if MYGO_HIGH_SPEED_MODE
    const float accel_mps2 = car_model.accel;
#else
    const SpeedProfile shape = mygo_active_speed_profile();
    const float accel_mps2 = vehicle_model_nominal_mps(shape.accel_rps2 * 1000);
#endif
    const float active_fan = 0.001f * (float)(v->fan_duty >= 350 ? v->fan_duty : FAN_RUN_PERMILLE);
    const ChassisTrackInput in = {
        .target_mean_mps = 0.001f * (float)mean_mm_s,
        .yaw_ref_rad_s = pose_radians(yaw_ref),
        .yaw_meas_rad_s = pose_radians(actual_yaw),
        .wheel_max_mps = wheel_max,
        .accel_mps2 = accel_mps2,
        .brake_mps2 = vm_brake_limit_at(active_fan),
        .dt_s = 0.001f * (float)clamp_int(dt, 0, 2 * WHEEL_PERIOD_MS),
        .asym_weight = 0.f,
        .turning = (v->photo_phase == PHOTO_PIVOT),
        .braking_to_stop = (v->photo_phase == PHOTO_TERMINAL),
        .allow_reverse = MYGO_ALLOW_REVERSE_WHEEL,
        .ground_scale = vm_ground_scale(active_fan),
        .fan_duty = active_fan,
    };
    const ChassisWheelGoals targets = chassis_tracking_step(&v->chassis, &in);
    goal[0] = vehicle_model_wheel_mrps(0, targets.left);
    goal[1] = vehicle_model_wheel_mrps(1, targets.right);
}

/* 照片路线主控周期决策：计算双帧确认带宽上限 + 无距离先验下的视距制动上限，并推进状态机 */
static void photo_control(Vehicle *v, uint32_t now, int dt, int cv, int goal[2])
{
    RouteControl *r = &v->route;
    if (now - v->photo_start_ms > 120000u) { stop(v, TIME_LIMIT); return; }
    if (now - v->fresh_view_ms > VIEW_MAX_AGE_MS) { stop(v, DRIVE_EXPIRED); return; }
    const bool line = v->photo_view.valid && sample_is_fresh(v->photo_view_ms, now, PHOTO_MAX_OBSERVATION_MS);
    if ((v->photo_phase == PHOTO_STRAIGHT || v->photo_phase == PHOTO_APPROACH || v->photo_phase == PHOTO_TERMINAL) &&
        now - v->photo_line_ms > 440u) { stop(v, NO_LINE); return; }
    const int active_fan_permille = (v->fan_duty >= 350) ? v->fan_duty : FAN_RUN_PERMILLE;
    const float active_fan = 0.001f * (float)active_fan_permille;
    const float scale = vm_ground_scale(active_fan);
    const float speed = .0005f * scale * (v->wheel[0].speed * vm_roll(0) + v->wheel[1].speed * vm_roll(1));
    int observe_limit = PHOTO_FALLBACK_MM_S;
    const RouteStep *step = route_plan_current(&v->plan);
    const int step_dist_mm = step ? route_plan_effective_dist_mm(&v->plan, v->plan.step_idx) : 0;
    if (v->photo_gap_ms) {
        const unsigned elapsed = now - v->fresh_view_ms;
        const unsigned gap = v->photo_gap_ms > elapsed ? v->photo_gap_ms : elapsed;
        observe_limit = PHOTO_CONFIRM_BAND_MM * 1000 / (int)(2u * gap + v->photo_uncertainty_ms + 1u);
        /* 段距仅过滤候选窗；仅当显式开启 MYGO_ENABLE_PRIOR_SPEED 且 ±90 mm 视觉重定位保持锚定时，
         * 在距弯口观测窗 (>500 mm) 外按制动包络平滑放开双帧确认上限与视距护栏。 */
        const bool prior_locked = MYGO_ENABLE_PRIOR_SPEED && step && step->action != ROUTE_STOP &&
                                  step_dist_mm > 0 && v->plan.photo.prior_anchored && line;
        if (MYGO_ENABLE_SURVEY_SPRINT && v->photo_phase == PHOTO_TERMINAL &&
            v->plan.photo.terminal_ready && line) {
            /* Settle to the lane-observation pace before the surveyed parking zone. */
            const RoutePhotoState *parking = &v->plan.photo;
            const int progress = parking->terminal_projection_mm +
                vehicle_model_odo_delta_mm(vehicle_odo(v), parking->terminal_origin_odo);
            const float zone_m = .001f * vision_ground_range_mm(PHOTO_PREVIEW_ROW);
            observe_limit = (int)lroundf(1000.f * vm_brake_envelope_at(
                .001f * (float)(step_dist_mm - progress) - zone_m,
                speed, .001f * (float)observe_limit,
                .001f * (float)(gap + v->photo_uncertainty_ms), active_fan));
        } else if (prior_locked) {
            const int rem_step_mm = step_dist_mm -
                vehicle_model_odo_delta_mm(vehicle_odo(v), v->plan.step_start_odo);
            if (rem_step_mm > MYGO_OBSERVE_WINDOW_MM) {
                const int unlocked_obs = (int)lroundf(1000.f * vm_brake_envelope_at(
                    0.001f * (float)(rem_step_mm - MYGO_OBSERVE_WINDOW_MM),
                    speed, 0.001f * (float)observe_limit,
                    0.001f * (float)(gap + v->photo_uncertainty_ms), active_fan));
                if (unlocked_obs > observe_limit) observe_limit = unlocked_obs;
            }
        } else if (step && step->action != ROUTE_STOP) {
            const float room = .001f * (vision_ground_range_mm(PHOTO_PREVIEW_ROW) - PHOTO_RANGE_ERROR_MM) -
                               car_model.radius;
            const int sight_limit = room > 0.f
                ? (int)(1000.f * vm_brake_envelope_at(room, speed, vm_turn_speed_at(active_fan),
                                                      .001f * (gap + v->photo_uncertainty_ms), active_fan))
                : PHOTO_FALLBACK_MM_S;
            if (observe_limit > sight_limit) observe_limit = sight_limit;
        }
    }
    if (!line) {
        int fallback_cap = PHOTO_FALLBACK_MM_S;
        const int hdg_err = abs_int(pose_wrap_mdeg(r->std_heading_mdeg - r->heading_mdeg));
        if (imu_ready(v, now) && v->photo_view_ms > 0 && hdg_err <= 12000 &&
            (!v->have_lane_fit || fabsf(v->lane_offset_m) <= .035f) &&
            now - v->photo_line_ms < 440u) {
            const uint32_t lost_ms = now - v->photo_line_ms;
            const int grace_cap = (int)lroundf(1000.f * vm_turn_speed_at(active_fan));
            if (grace_cap > PHOTO_FALLBACK_MM_S) {
                if (lost_ms <= MYGO_LINE_GLITCH_GRACE_MS) {
                    fallback_cap = grace_cap;
                } else {
                    const int span_ms = 440 - MYGO_LINE_GLITCH_GRACE_MS;
                    const int decay_ms = (int)lost_ms - MYGO_LINE_GLITCH_GRACE_MS;
                    fallback_cap = grace_cap - (grace_cap - PHOTO_FALLBACK_MM_S) * decay_ms / span_ms;
                }
            }
        }
        if (observe_limit > fallback_cap) observe_limit = fallback_cap;
    }
    int scaled_mrps = STRAIGHT_SPEED * MYGO_SPEED_SCALE_PERMILLE / 1000;
    if (cv < 760) scaled_mrps = scaled_mrps * clamp_int(cv - 700, 20, 60) / 60;
    if (scaled_mrps < 1600) scaled_mrps = 1600;
    if (step && step->cruise_rps > 0 && scaled_mrps > step->cruise_rps * 1000) scaled_mrps = step->cruise_rps * 1000;
    int cruise_mm_s = (int)(scaled_mrps * .5f * (vm_roll(0) + vm_roll(1)) * scale);
    const int line_yaw_ref = photo_line_ref(v, line, speed);
    if (line && v->have_lane_fit &&
        (v->photo_phase == PHOTO_STRAIGHT || v->photo_phase == PHOTO_APPROACH ||
         (MYGO_ENABLE_SURVEY_SPRINT && v->photo_phase == PHOTO_TERMINAL))) {
        const float err_cap_mps = vm_error_speed_cap(
            v->lane_offset_m,
            pose_radians(pose_wrap_mdeg(r->std_heading_mdeg - r->heading_mdeg)),
            0.001f * PHOTO_FALLBACK_MM_S,
            0.001f * (float)cruise_mm_s);
        const int err_cap_mm_s = (int)lroundf(1000.f * err_cap_mps);
        if (cruise_mm_s > err_cap_mm_s) cruise_mm_s = err_cap_mm_s;
    }
    float along = 0.f, across = 0.f;
    const bool anchored = photo_corner_vector(v, &along, &across);
    const RoutePhotoInput input = {
        .now_ms = now,
        .odo = vehicle_odo(v),
        .heading_mdeg = r->heading_mdeg,
        .yaw_mdeg_s = v->yaw_cdps * 10,
        .yaw_valid = imu_ready(v, now),
        .speed_mm_s = (int)lroundf(1000.f * speed),
        .cruise_mm_s = cruise_mm_s,
        .observe_limit_mm_s = observe_limit,
        .line_yaw_ref_mdeg_s = line_yaw_ref,
        .exit_progress_valid = anchored,
        .exit_progress_mm = (int)lroundf(along),
        .line_valid = line,
        .fan_permille = active_fan_permille,
    };
    const int previous_step = v->plan.step_idx;
    const RoutePhotoCommand cmd = route_plan_tick_photo(&v->plan, &input);
    if (cmd.phase == PHOTO_PIVOT && v->photo_phase != PHOTO_PIVOT) {
        v->photo_view.valid = 0;
        v->have_lane_fit = false;
    }
    if (v->plan.step_idx != previous_step) {
        /* 仅重置跨步节点锚点与观察起点，保留新鲜有效的同走廊主循线避免出弯步骤刹至 280 mm/s */
        v->photo_step_since_ms = now;
        v->photo_exit_step = 0;
        v->have_lane_fit = false;
    }
    v->photo_phase = cmd.phase;
    v->photo_reason = cmd.reason;
    v->photo_mean = cmd.mean_mm_s;
    v->photo_yaw_ref = cmd.yaw_ref_mdeg_s;
    v->photo_exit_confirmations = cmd.exit_confirmations;
    if (MYGO_ENABLE_DRS && v->fan_ramp_ms >= FAN_LEAD_MS) {
        v->fan_target = (cmd.drs_eligible && speed > 1.0f)
            ? MYGO_FAN_DRS_PERMILLE : MYGO_FAN_CORNER_PERMILLE;
    } else {
        v->fan_target = FAN_RUN_PERMILLE;
    }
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
    if (r->corners != v->plan.photo.completed_turns || cmd.reason == PHOTO_REASON_EXIT_CONFIRMED ||
        cmd.reason == PHOTO_REASON_STRAIGHT_PASSED || cmd.phase == PHOTO_RECOVERY)
        r->std_heading_mdeg = cmd.exit_heading_mdeg;
    if (cmd.phase == PHOTO_PIVOT) r->turn_dir = v->plan.photo.direction;
    r->corners = v->plan.photo.completed_turns;
    const bool have_corner = photo_corner_vector(v, &along, &across);
    photo_exit_hint(v, cmd.phase == PHOTO_PIVOT || cmd.phase == PHOTO_RECOVERY, have_corner, across);
    r->yaw_goal = cmd.yaw_ref_mdeg_s / 10;
    const int measured = input.yaw_valid ? input.yaw_mdeg_s : cmd.yaw_ref_mdeg_s;
    photo_wheel_targets(v, cmd.mean_mm_s, cmd.yaw_ref_mdeg_s, measured, dt, goal);
    r->left_command = goal[0];
    r->right_command = goal[1];
}

/* ==================== 2/5 ms 轮速观测、斜率整形与底盘 PWM 分配 ==================== */

static void update_wheels(Vehicle *v, bool active, int delta[2], int dt, int cv, uint32_t now)
{
    RouteControl *route = &v->route;
    int goal[2] = {0};
    const int cpr[2] = {LEFT_COUNTS_PER_REV, RIGHT_COUNTS_PER_REV};
    for (int i = 0; i < 2; ++i) wheel_observe(&v->wheel[i], delta[i], cpr[i], dt);
    if (active) {
        photo_control(v, now, dt, cv, goal);
        if (route->phase == FAULT) return;
        if (route->phase >= PARKED) {
            board_drive_cut();
            v->duty[0] = v->duty[1] = v->fan_duty = 0;
            v->target[0] = v->target[1] = 0;
            v->wheel_dir[0] = v->wheel_dir[1] = (WheelDirection){0};
            chassis_tracking_reset(&v->chassis);
            wheel_servo_reset(&v->servo);
            record_trace(v, now, cv);
            return;
        }
    }
    /* 发车前 450 ms 仅风机爬坡；风机就绪后每次控制周期校验电气脉冲反馈 */
    if (!active || v->fan_ramp_ms < FAN_LEAD_MS) {
        goal[0] = goal[1] = 0;
        chassis_tracking_reset(&v->chassis);
    }
    /* 在风机起转爬坡阶段完成首次电气脉冲核验，早于左右轮驱动放行 */
    if (active && v->fan_duty >= FAN_RUN_PERMILLE / 2 && !board_fan_signal_ok()) {
        v->wheel_dir[0] = v->wheel_dir[1] = (WheelDirection){0};
        stop(v, FAN_SIGNAL);
        return;
    }

    int previous_total = abs_int(v->duty[0]) + abs_int(v->duty[1]);
    int previous_stall[2] = {v->wheel[0].stall_ms, v->wheel[1].stall_ms};
    for (int i = 0; i < 2; ++i) {
        WheelLoop *wheel = &v->wheel[i];
        wheel_record_target(wheel, goal[i], dt);
        v->target[i] = goal[i];
        v->duty[i] = 0;
        if (goal[i] && wheel->speed * wheel->sign < -1600 && wheel->sign_ms > 220) {
            v->wheel_dir[0] = v->wheel_dir[1] = (WheelDirection){0};
            stop(v, WRONG_WAY);
            return;
        }
    }
    if (!active) return;

    if (v->fan_ramp_ms < FAN_LEAD_MS) {
        chassis_tracking_reset(&v->chassis);
        wheel_servo_reset(&v->servo);
        v->duty[0] = v->duty[1] = 0;
        v->wheel_dir[0] = v->wheel_dir[1] = (WheelDirection){0};
        v->fan_ramp_ms = clamp_int(v->fan_ramp_ms + dt, 0, FAN_LEAD_MS);
        v->fan_duty = v->fan_ramp_ms * FAN_RUN_PERMILLE / FAN_LEAD_MS;
        if (!board_drive_apply(0, 0, v->fan_duty))
            stop(v, board_drive_expired() ? DRIVE_EXPIRED : MOTOR_CLOCK);
        return;
    }

    /* 按实测 0.8 V / 总占空比压降模型对双轮总绝对占空比做增量预算限流，防止拉低电压误触 7.20 V 停驱 */
    int budget = clamp_int(previous_total + (cv - 738) * 12, 0, 2 * RUN_DUTY_LIMIT);
    const float servo_dt = dt <= 2 * WHEEL_PERIOD_MS ? 0.001f * dt : 0.f;
    const WheelServoOutput request = wheel_servo_update(&v->servo,
        vehicle_model_wheel_mps(0, goal[0]), vehicle_model_wheel_mps(1, goal[1]),
        vehicle_model_wheel_mps(0, v->wheel[0].speed), vehicle_model_wheel_mps(1, v->wheel[1].speed),
        0.001f * RUN_DUTY_LIMIT, 0.001f * budget, (float)cv, servo_dt);
    float applied_l = request.left_pwm;
    float applied_r = request.right_pwm;
    const RouteStep *step = route_plan_current(&v->plan);
    if (v->photo_phase == PHOTO_APPROACH && step &&
        (step->action == ROUTE_LEFT || step->action == ROUTE_RIGHT)) {
        if (goal[0] >= 0) applied_l = wheel_servo_forward_brake(applied_l, .001f * v->wheel[0].speed);
        if (goal[1] >= 0) applied_r = wheel_servo_forward_brake(applied_r, .001f * v->wheel[1].speed);
    } else if (v->photo_phase == PHOTO_TERMINAL) {
        applied_l = wheel_servo_forward_brake(applied_l, -v->servo.left.error_rps);
        applied_r = wheel_servo_forward_brake(applied_r, -v->servo.right.error_rps);
    }
    if (!MYGO_ALLOW_REVERSE_WHEEL) {
        if (applied_l < 0.f) applied_l = 0.f;
        if (applied_r < 0.f) applied_r = 0.f;
    }
    /* 截断取整保持 |duty[0]| + |duty[1]| 严格落在预算内，并在伺服回算前应用 2 ms 换向死区 */
    int req_l = (int)(1000.f * applied_l);
    int req_r = (int)(1000.f * applied_r);
    int blanked_l = 0, blanked_r = 0;
    v->duty[0] = wheel_commutate_ex(&v->wheel_dir[0], req_l, now, &blanked_l);
    v->duty[1] = wheel_commutate_ex(&v->wheel_dir[1], req_r, now, &blanked_r);
    if (blanked_l) applied_l = 0.f;
    if (blanked_r) applied_r = 0.f;
    /* 按偏航分配与电压限流后实际下发的占空比判定堵转 */
    for (int i = 0; i < 2; ++i) {
        WheelLoop *wheel = &v->wheel[i];
        wheel->stall_ms = abs_int(goal[i]) >= 400 && abs_int(wheel->speed) < 130 && v->duty[i] * wheel->sign >= 140
                          ? previous_stall[i] + dt : 0;
        if (wheel->stall_ms > 700) { stop(v, NO_PROGRESS); return; }
    }
    if (v->fan_ramp_ms < FAN_LEAD_MS) {
        v->fan_ramp_ms = clamp_int(v->fan_ramp_ms + dt, 0, FAN_LEAD_MS);
        v->fan_duty = v->fan_ramp_ms * FAN_RUN_PERMILLE / FAN_LEAD_MS;
    } else {
        const int fan_target = v->fan_target >= 350 ? v->fan_target : FAN_RUN_PERMILLE;
        v->fan_duty += clamp_int(fan_target - v->fan_duty, -2 * dt, 2 * dt);
    }
    if (!board_drive_apply(v->duty[0], v->duty[1], v->fan_duty)) {
        stop(v, board_drive_expired() ? DRIVE_EXPIRED : MOTOR_CLOCK);
        return;
    }
    wheel_servo_accept(&v->servo, applied_l, applied_r);
}

/* 2/5 ms 周期控制节拍：更新统计间隔、惯导、安全互锁、编码器累计、位姿记录、轮速输出及 CPU1 提示 */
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
    const bool imu_gap = active && !imu_ready(v, now);
    update_inertial(v, active && !imu_gap);
    uint32_t checked = board_now_ms();
    const bool imu_valid = !imu_gap && imu_ready(v, checked);
    if (imu_valid) v->filtered_yaw += (v->yaw_cdps - v->filtered_yaw) / 4;
    int cv = 0;
    if (active) {
        cv = board_battery_cv();
        enum Fault fault = 0;
        if (board_drive_expired() || ((v->duty[0] || v->duty[1]) &&
            !sample_is_fresh(v->fresh_view_ms, checked, VIEW_MAX_AGE_MS))) fault = DRIVE_EXPIRED;
        else if (board_key_pressed()) fault = KEY_STOP;
        else if (!imu_valid) fault = IMU_LOST;
        else if (v->tilt_ms >= TILT_HOLD_MS) fault = TILT_LIMIT;
        else if (cv < MIN_BATTERY_CV || cv > MAX_BATTERY_CV) fault = VOLTAGE;
        if (fault) {
            stop(v, fault);
            record_control_trace(v, checked, dt, cv, imu_valid);
            return;
        }
    }
    int delta[2];
    board_encoder_delta(delta);
    if (active && v->fan_ramp_ms >= FAN_LEAD_MS) {
        const float raw = .5f * (delta[0] * (vehicle_model_metres_per_count(0) / vehicle_model_metres_per_count(1)) +
                                 delta[1]);
        v->powered_odo_correction += raw * (vm_ground_scale(.001f * v->fan_duty) - 1.f);
    }
    v->count[0] += delta[0];
    v->count[1] += delta[1];
    photo_record_pose(v, checked);
    update_wheels(v, active, delta, dt, cv, checked);
    if (active) record_control_trace(v, checked, dt, cv, imu_valid);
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
    uint32_t latest_sequence = 0, latest_observed = 0, latest_uncertainty = 0;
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
                   w->previous_step == hint.photo_step &&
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
    /* 历史批采模拟接口仅提供整批完成时间戳 */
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

    /* The pre-capture hint determines which route step owns the pixels. */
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
    pkt.reset_gen = hint.reset_gen;
    pkt.view = (RouteView){0, 48, 48, -1, -1, -1, 0, 0};

    if (captured) {
        if (w->last_camera_seq && w->previous_step != hint.photo_step) {
            w->guide_tick = w->gap_tick = 0;
            w->upper = (UpperHistory){0};
        }
        w->previous_step = hint.photo_step;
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
        if (has_next) {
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
                : vision_exit_stripe(exit_pixels, hint.exit_near_hint, hint.exit_far_hint);
            pkt.exit_bend = hint.exit_bend;
            pkt.exit_observed_ms = has_next ? latest_observed : older_observed;
            pkt.exit_sequence = has_next ? latest_sequence : sequence;
            pkt.exit_uncertainty_ms = has_next ? latest_uncertainty : uncertainty;
        }
        RouteView view = {0, 48, 48, -1, -1, -1, 0, 0};
        int icon = 0;
        int dir = hint.turn_dir < 0 ? -1 : 1;
        int near_exit = hint.corners && hint.age_ms < 2000 &&
                        (hint.phase == STRAIGHT || hint.phase == FINAL_LINE);
        int late = hint.photo_phase == PHOTO_RECOVERY ||
                   (hint.phase == PIVOT && ((hint.heading_mdeg - hint.pivot_start_mdeg) * dir) >= 75000);
        int follow = (hint.phase == STRAIGHT && hint.photo_phase != PHOTO_RECOVERY) || hint.phase == FINAL_LINE;
        int mode = ((hint.phase == PIVOT || hint.photo_phase == PHOTO_RECOVERY || near_exit) ? FIND_EXIT : 0) |
                   ((late || follow) ? FIND_COMPONENT : 0) |
                   ((follow && hint.exit_lock_ms > 0) ? FIND_FAR_ONLY : 0);

        /* 1. 主场基础巡线、Far-to-Near 拟合和轮廓/出弯分析。 */
        view = vision_route_thresholds(primary, (mode & FIND_FAR_ONLY) != 0, thresholds, global, 0);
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
            !paired_edges && view.elbow_y < 0 && has_next) {
            RouteControl hint_route = {0};
            hint_route.guide_distance = hint.guide_distance;
            hint_route.guide_heading = hint.guide_heading;
            hint_route.heading_mdeg = hint.heading_mdeg;
            hint_route.unseen_ms = (short)hint.unseen_ms;

            RouteView candidate = view;
            /* 双场配对辅助函数按时间先后要求：后一场提供末位观测，首场基准视图须基于旧帧像素提取 */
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
                if (proof >= 8) {
                    view.valid = 4;
                    w->upper.renewals = w->upper.renewals;
                } else {
                    view.valid = 3;
                }
                if (proof == 5) {
                    view.valid = PAIRED_GAP;
                    w->gap_fields++;
                    w->gap_tick = now;
                    w->gap_odo = odo;
                }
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

        if (hint.phase == STRAIGHT || hint.phase == APPROACH) {
            vision_junction_candidates_thresholds(primary, &view, thresholds, PHOTO_PREVIEW_ROW,
                                                  &pkt.junctions, 0);
            pkt.junction = pkt.junctions.count ? pkt.junctions.candidates[0].junction
                                               : (JunctionView){.cx = -1, .cy = -1};
        }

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

    if (has_pkt && pkt.reset_gen != v->reset_gen) return;
    const bool active = v->route.phase > WAIT && v->route.phase < PARKED;
    if (pkt.captured && (!pkt.cam_sequence ||
        (v->frame_sequence && (int32_t)(pkt.cam_sequence - v->frame_sequence) <= 0))) return;
    const bool same_step = !active || pkt.photo_step == v->plan.step_idx;
    const bool post_step_observed = !active || (int32_t)(pkt.observed_ms - v->photo_step_since_ms) >= 0;
    v->last_decision = now;
    if (pkt.captured) {
        v->frame_sequence = pkt.cam_sequence;
        v->frames++;
    }

    int cv = board_battery_cv();
    uint32_t decide_now = board_now_ms();
    bool pkt_fresh = pkt.captured && sample_is_fresh(pkt.completed_ms, decide_now, CAMERA_WAIT_MS + 40u);
    bool usable = pkt_fresh && (v->route.phase != WAIT || imu_ready(v, decide_now));
    PoseSample capture_pose = {0};
    bool view_fresh = usable && post_step_observed &&
                      sample_is_fresh(pkt.support_ms, decide_now, PHOTO_MAX_OBSERVATION_MS) &&
                      sample_is_fresh(pkt.observed_ms, decide_now, PHOTO_MAX_OBSERVATION_MS) &&
                      (!active || photo_pose_at(v, pkt.observed_ms, &capture_pose));
    if (!active || view_fresh)
        v->view = view_fresh ? pkt.view : (RouteView){0, 48, 48, -1, -1, -1, 0, 0};

    int was_wait = v->route.phase == WAIT;
    if (was_wait)
        route_start_update(&v->route, v->view, usable, board_key_pressed(), cv,
                           dt > 10000 ? 10000 : (int)dt);
    if (view_fresh) {
        v->photo_view = pkt.view;
        v->photo_view_ms = pkt.support_ms;
        if (v->photo_view.valid && v->photo_phase != PHOTO_PIVOT && v->photo_phase != PHOTO_RECOVERY) {
            v->photo_line_ms = pkt.support_ms;
            if (active && pkt.view.valid == 1 && pkt.view.support >= 35)
                remember_heading(&v->route, pkt.view, capture_pose.odo);
        }
    }
    if (pkt_fresh && pkt.gap_ms) {
        /* 相机交付延迟增大时立刻抬升间隔估计，帧率恢复后按 7/8 指数平滑回落 */
        const uint32_t decayed = v->photo_gap_ms - v->photo_gap_ms / 8u;
        v->photo_gap_ms = pkt.gap_ms > decayed ? pkt.gap_ms : decayed;
        v->photo_uncertainty_ms = pkt.uncertainty_ms;
        const uint32_t age = decide_now - pkt.observed_ms;
        if (age <= PHOTO_MAX_OBSERVATION_MS) v->photo_uncertainty_ms += age;
    }
    if (same_step) {
        v->photo_ports = pkt.junction.ports;
        v->photo_junction_row = pkt.junction.cy;
    }
    if (was_wait && v->route.phase == STRAIGHT) {
        v->photo_step_since_ms = decide_now;
        v->photo_start_ms = v->photo_line_ms = decide_now;
        v->have_lane_fit = false;
        route_plan_init(&v->plan, MYGO_NUMBERED_PHOTO_PLAN, MYGO_NUMBERED_PHOTO_STEP_COUNT,
                        vehicle_odo(v), v->route.heading_mdeg);
#if MYGO_ENABLE_SURVEY_SPRINT
        /* dimensions-v2 centreline, splitting the second leg at the through junction.
         * The terminal distance comes from MYGO_NUMBERED_PHOTO_PLAN. */
        static const RoutePriorProfile survey = {
            .count = MYGO_NUMBERED_PHOTO_STEP_COUNT,
            .dist_mm = {1633, 590, 1275, 830, 800, 1210, 476, 1592, 1065, 904, 589, 689,
                        800, 461, 545, 426, 540, 880, 540, 795, 545, 1177, 1865, 0},
            .valid = {1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1},
            .from_corner_centres = 1,
        };
        route_plan_load_prior(&v->plan, &survey);
#endif
    } else if (view_fresh && active && same_step) {
        photo_accept_vision(v, &pkt, decide_now);
    }
    if (usable && v->view.valid && !v->route.misses &&
        (v->route.phase == STRAIGHT || v->route.phase == FINAL_LINE))
        v->route.guide_heading = pkt.sampled_heading;
    if (view_fresh) {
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
        chassis_tracking_reset(&v->chassis);
        wheel_servo_reset(&v->servo);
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
