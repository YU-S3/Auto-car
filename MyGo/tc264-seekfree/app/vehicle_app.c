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

/* 阶段 3.2：照片拓扑路线模式开关（0=精密速度表与视觉重定位；1=route_plan 照片转向表+视觉路口+陀螺转角） */
#ifndef MYGO_ROUTE_PLAN_MODE
#define MYGO_ROUTE_PLAN_MODE 0
#endif

/* ==================== 调度周期与安全超时常量 ==================== */
enum {
    VISION_INTERVAL_MS = MYGO_VISION_INTERVAL_MS, /* 视觉决策最小间隔 (ms)：低速 55ms / 高速 12ms */
    PHOTO_TURN_TIMEOUT_MS = 2500,
    CAMERA_WAIT_MS = 100,       /* 等待单次采图完成的超时容限 (ms) */
    IMU_MAX_AGE_MS = 220,       /* IMU 新鲜度上限 (ms) */
    VIEW_MAX_AGE_MS = 450,      /* 轮组驱动期间允许的最长视觉滞后 (ms)，超时触发 DRIVE_EXPIRED */
    LOST_LINE_COAST_MS = 180,   /* 逼近阶段丢失视野的短时滑行容限 (ms) */
    FAN_RUN_PERMILLE = 350,     /* 负压风机目标占空比 (35%) */
    FAN_LEAD_MS = 450,          /* 发车时风机先行爬坡时间 (ms)，未满前禁止轮组出力 */
    MIN_BATTERY_CV = 720,       /* 最低允许电池电压 7.20 V */
    MAX_BATTERY_CV = 1260,      /* 最高允许电池电压 12.60 V */
    TILT_MIN_PROJ_MG = 650,     /* 沿标定重力方向最小加速度投影阈值 (~49.5° 倾角) */
    TILT_HOLD_MS = 120,         /* 姿态倾仰/翘头保护连续触发时长阈值 (ms) */
    TRACE_CAPACITY = 64         /* 调试诊断环形缓冲深度 */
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
    int count[2];              /* 左右轮累计编码器里程（前进为正） */
    int duty[2];               /* 左右轮当前输出占空比 (‰) */
    int target[2];             /* 上一控制周期经整形后的轮速目标 (mrps) */
    int gravity_mg[3];         /* 静置阶段标定的三轴重力投影向量 (mg) */
    int bias_samples, quiet_samples, bias_sum, bias, yaw_cdps, filtered_yaw;
    int fan_ramp_ms, fan_duty;
    int settle_ms;             /* 直道稳态降速保持剩余时间 (ms) */
    int tilt_ms;               /* 持续倾仰/翘头累计时长 (ms) */
    uint32_t last_tick, next_tick, last_decision, imu_ms, fresh_view_ms, frame_sequence, frames;
    uint32_t last_mbox_seq, reset_gen;
    uint32_t missed_slots, max_tick_gap_ms;
#if MYGO_ROUTE_PLAN_MODE
    uint32_t photo_start_ms, photo_line_ms;
#endif
    bool imu_seen, camera_ready;
} Vehicle;

typedef struct {
    UpperHistory upper;        /* 双场上沿拟合连续性历史（CPU1 私有） */
    IconLog icon_log;          /* 印刷元件里程去重日志（CPU1 私有，不参与控制） */
    uint32_t last_vision_ms, last_camera_seq, guide_tick, gap_tick, frames, reset_gen;
    int guide_odo, guide_near, guide_far, gap_odo;
    unsigned edge_fields, gap_fields;
} VisionWorker;

typedef struct {
    uint32_t ms, frame, tick_gap_ms, missed_slots;
    int phase, fault, corners, near_x, far_x, left, right, yaw_cdps, battery_cv;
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
        v->yaw_cdps, v->last_tick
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
    v->course.speed_integral = 0.f;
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

/* ==================== 5 ms 轮速闭环、陀螺阻尼与目标整形 ==================== */

static void update_wheels(Vehicle *v, bool active, int delta[2], int dt, int cv, uint32_t now)
{
    RouteControl *route = &v->route;
    int goal[2] = {0};
    const int cpr[2] = {LEFT_COUNTS_PER_REV, RIGHT_COUNTS_PER_REV};
#if !MYGO_ROUTE_PLAN_MODE
    for (int i = 0; i < 2; ++i) wheel_observe(&v->wheel[i], delta[i], cpr[i], dt);
#endif
    if (active) {
#if MYGO_ROUTE_PLAN_MODE
        if (now - v->photo_line_ms > 440u) { stop(v, NO_LINE); return; }
        if (now - v->photo_start_ms > 120000u) { stop(v, TIME_LIMIT); return; }
        route->age_ms += dt;
        if (route->phase == PIVOT) {
            int turned = (route->heading_mdeg - route->pivot_start_mdeg) * route->turn_dir;
            if (turned < -18000 || turned > 112000 || route->age_ms > PHOTO_TURN_TIMEOUT_MS) {
                stop(v, TURN_LIMIT);
                return;
            }
            rolling_turn(route, v->filtered_yaw, dt);
            goal[0] = route->left_command;
            goal[1] = route->right_command;
        } else {
            int base = STRAIGHT_SPEED * MYGO_SPEED_SCALE_PERMILLE / 1000;
            if (base < 1600) base = 1600;
            int steer = 0;
            if (v->view.valid) {
                int lat = v->view.near_x - STRAIGHT_CENTRE_X;
                int tan_err = v->view.far_x - v->view.near_x;
                steer = clamp_int(lat * 45 + tan_err * 95, -base / 2, base / 2);
            } else {
                int head_err = (route->std_heading_mdeg - route->heading_mdeg) % 360000;
                if (head_err > 180000) head_err -= 360000;
                if (head_err < -180000) head_err += 360000;
                steer = clamp_int(-head_err / 15, -base / 3, base / 3);
            }
            goal[0] = clamp_int(base + steer, 200, MAX_WHEEL_SPEED);
            goal[1] = clamp_int(base - steer, 200, MAX_WHEEL_SPEED);
            route->left_command = goal[0];
            route->right_command = goal[1];
        }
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
    /* Photo route uses the independent wheel PI. The numbered route shapes
     * its mean and yaw references before the single course allocator. */
    if (goal[0] || goal[1]) {
        RouteView recent = v->view;
        if (!sample_is_fresh(v->fresh_view_ms, now, LOST_LINE_COAST_MS)) recent.valid = 0;
        SpeedProfile shape = mygo_active_speed_profile();
        shape.accel_rps2 = 580;
        shape.decel_rps2 = 480;
        shape_wheel_targets_profiled(goal, v->target, dt, 0,
                                     recent, v->filtered_yaw, &shape, &v->settle_ms);
    }

    /* 双轮独立 PI 闭环 + 轮间平衡微调 + 偏航前馈分配 + 电池压降预算限流 + 堵转/反转保护 */
    const int balance = wheel_balance(v->wheel, goal);
    const bool line_load = !route->misses && (v->view.valid || route->phase == APPROACH) && route->phase != PIVOT;
    const bool corner_load = route->phase == PIVOT && !route->misses && route->yaw_goal != 0;
    const bool turn_left = route->turn_dir >= 0;
#endif
    int previous_total = v->duty[0] + v->duty[1];
    int previous_stall[2] = {v->wheel[0].stall_ms, v->wheel[1].stall_ms};
    for (int i = 0; i < 2; ++i) {
        WheelLoop *wheel = &v->wheel[i];
#if MYGO_ROUTE_PLAN_MODE
        int requested;
        int breakaway = line_load ? (i ? RIGHT_BREAKAWAY : LEFT_BREAKAWAY) : 0;
        if (corner_load) breakaway = ((i == 1) == turn_left) ? OUTER_BREAKAWAY : 90;
        int trim = i ? -balance : balance;
        v->duty[i] = speed_update(wheel, goal[i], delta[i], cpr[i], dt, trim, breakaway, &requested);
        v->target[i] = requested;
#else
        wheel_record_target(wheel, goal[i], dt);
        v->target[i] = goal[i];
        v->duty[i] = 0;
#endif
        if (goal[i] && wheel->speed * wheel->sign < -1600 && wheel->sign_ms > 220) {
            stop(v, WRONG_WAY);
            return;
        }
    }
    if (!active) return;

    /* 按实测 0.8 V / 总占空比压降模型对双轮总占空比做增量预算限流，防止拉低电压误触 7.20 V 停驱 */
    int budget = clamp_int(previous_total + (cv - 738) * 12, 0, 2 * RUN_DUTY_LIMIT);
#if !MYGO_ROUTE_PLAN_MODE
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
        int fan_target = (!MYGO_ROUTE_PLAN_MODE && course_drs_eligible(&v->course, route))
                         ? FAN_DRS_PERMILLE : FAN_RUN_PERMILLE;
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
    if (dt < VISION_INTERVAL_MS) {
        return false;
    }

    uint32_t sequence = 0, completed = 0;
    bool has_next = false;
    bool captured = board_camera_take(frame, next_frame, &has_next, &sequence, &completed) &&
                    sequence != w->last_camera_seq &&
                    sample_is_fresh(completed, board_now_ms(), CAMERA_WAIT_MS);
    if (!captured && dt < VISION_INTERVAL_MS + CAMERA_WAIT_MS) {
        return false;
    }

    /* 采图完成后再读一次控制提示，使 sampled_heading 紧贴 DMA 结束时刻的实测航向 */
    (void)control_hint_read(&hint_mbox, &hint);
    int sampled_heading = hint.heading_mdeg;
    w->last_vision_ms = now;

    VisionPacket pkt = {0};
    pkt.captured = captured;
    pkt.captured_ms = now;
    pkt.completed_ms = completed;
    pkt.sampled_heading = sampled_heading;
    pkt.odo = hint.odo;
    pkt.view = (RouteView){0, 48, 48, -1, -1, -1, 0, 0};

    if (captured) {
        w->last_camera_seq = sequence;
        pkt.cam_sequence = sequence;
#if !MYGO_ROUTE_PLAN_MODE
        if (hint.exit_bend) {
            /* A paired result reports the second field's completion time. */
            pkt.exit_stripe = vision_exit_stripe(has_next ? next_frame : frame,
                                                hint.exit_near_hint, hint.exit_far_hint);
            pkt.exit_bend = hint.exit_bend;
            unsigned lag = hint.sampled_ms - completed;
            if (lag <= CAMERA_WAIT_MS) pkt.sampled_heading -= hint.yaw_cdps * (int)lag / 100;
        }
#endif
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
        int paired_edges = vision_analyse(frame, &view, mode, hint.phase != WAIT ? &icon : 0, 0);

        /* 2. 弯道末段发现元件包络时，必须由紧邻下一场图像交叉验证才可晋升为 MATCHING_FIELDS */
        if (paired_edges == OBJECT_GUIDE && late && has_next) {
            RouteView other = {0};
            other.threshold = vision_adaptive_cut(next_frame);
            if (vision_component_guide(next_frame, &other, 0) &&
                vision_agree_on_guide(view, other)) {
                paired_edges = MATCHING_FIELDS;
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
            int proof = vision_recover_guide(frame, &candidate, w->guide_near,
                                             w->guide_far, leaving, 0);
            if (proof && has_next) {
                RouteView other;
                vision_analyse(next_frame, &other, 0, 0, 0);
                if (vision_recover_guide(next_frame, &other, w->guide_near,
                                         w->guide_far, leaving, 0) == proof &&
                    vision_agree_on_guide(candidate, other)) {
                    view = candidate;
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
            int proof = vision_current_pair(frame, next_frame, &candidate, 0);
            if (proof >= 8 && (!w->guide_tick || !hint.fresh_view_ms ||
                !accept_upper_pair(&w->upper, &hint_route, candidate, proof, w->guide_odo, w->guide_near,
                                   w->guide_far, (int)(now - w->guide_tick), odo,
                                   (int)(now - hint.fresh_view_ms), completed, 1u,
                                   sampled_heading))) {
                proof = 0;
            }
            if (proof) view = candidate;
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
#if MYGO_ROUTE_PLAN_MODE
        pkt.junction = vision_detect_junction(frame, &view, 0);
#endif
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

    if (pkt.captured && pkt.cam_sequence == v->frame_sequence) return;
    v->last_decision = now;
    v->view = pkt.view;
    v->route.paired_edges = pkt.paired_edges;
    if (pkt.captured) {
        v->frame_sequence = pkt.cam_sequence;
#if !MYGO_ROUTE_PLAN_MODE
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
    int was_wait = v->route.phase == WAIT;
    if (was_wait)
        route_decide_timed(&v->route, v->view, usable, board_key_pressed(), cv,
                       dt > 10000 ? 10000 : (int)dt, v->count[0], v->count[1],
                       v->duty[0] >= 140 || v->duty[1] >= 140,
                       (int)(decide_now - v->fresh_view_ms));
#if MYGO_ROUTE_PLAN_MODE
    if (usable && v->view.valid && sample_is_fresh(pkt.completed_ms, decide_now, CAMERA_WAIT_MS))
        v->photo_line_ms = pkt.completed_ms;
    if (was_wait && v->route.phase == STRAIGHT) {
        v->photo_start_ms = v->photo_line_ms = decide_now;
        route_plan_init(&v->plan, MYGO_NUMBERED_PHOTO_PLAN, 23,
                        lap_odo(v->count[0], v->count[1]), v->route.heading_mdeg);
    } else if (v->route.phase > WAIT && v->route.phase < PARKED) {
        int action = ROUTE_STRAIGHT, target_heading = v->route.std_heading_mdeg;
        int odo = lap_odo(v->count[0], v->count[1]);
        route_plan_update(&v->plan, &pkt.junction, odo, v->route.heading_mdeg,
                          dt > 10000 ? 10000 : (int)dt, &action, &target_heading);
        v->route.corners = v->plan.step_idx;
        if (action == ROUTE_STOP) {
            enter_phase(&v->route, PARKED, v->count[0], v->count[1]);
        } else if (action == ROUTE_LEFT || action == ROUTE_RIGHT) {
            if (v->route.phase != PIVOT) {
                v->route.turn_dir = action == ROUTE_LEFT ? 1 : -1;
                enter_phase(&v->route, PIVOT, v->count[0], v->count[1]);
                v->route.std_heading_mdeg = v->route.heading_mdeg;
            }
        } else if (v->route.phase != STRAIGHT) {
            enter_phase(&v->route, STRAIGHT, v->count[0], v->count[1]);
            v->route.std_heading_mdeg = target_heading;
            v->route.yaw_goal = 0;
        }
    }
#endif
    if (usable && v->view.valid && !v->route.misses &&
        (v->route.phase == STRAIGHT || v->route.phase == FINAL_LINE))
        v->route.guide_heading = pkt.sampled_heading;
    if (pkt_fresh)
        v->fresh_view_ms = pkt.completed_ms;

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
