/**
 * @file vehicle_app.c
 * @brief 整车应用调度器：5 ms 高频惯导/轮速闭环 + 55 ms 双场视觉决策与诊断追踪。
 *
 * 模块数据流：board_camera -> vision / vision_features -> outer_lap -> wheel_speed -> board_drive。
 * 并发与安全：
 *   - 单线程协同调度，vehicle.route 仅由此模块串行写入；
 *   - 任意执行器异常、视觉过期(>450ms)、IMU 失联(>220ms)或压差故障立即调用 stop() 锁死停机；
 *   - trace[64] 环形诊断缓冲保留在 cpu0_dsram 中，可通过调试器在停机后直接导出分析。
 */
#include "vehicle_app.h"

#include "../board/board.h"
#include "../control/icon_log.h"
#include "../control/outer_lap.h"
#include "../control/outer_lap_params.h"
#include "../control/vision.h"
#include "../control/vision_features.h"
#include "../control/wheel_speed.h"

/* ==================== 调度周期与安全超时常量 ==================== */
enum {
    VISION_INTERVAL_MS = MYGO_VISION_INTERVAL_MS, /* 视觉决策最小间隔 (ms)：低速 55ms / 高速 12ms */
    CAMERA_WAIT_MS = 100,       /* 等待单次采图完成的超时容限 (ms) */
    IMU_MAX_AGE_MS = 220,       /* IMU 新鲜度上限 (ms) */
    VIEW_MAX_AGE_MS = 450,      /* 轮组驱动期间允许的最长视觉滞后 (ms)，超时触发 DRIVE_EXPIRED */
    LOST_LINE_COAST_MS = 180,   /* 逼近阶段丢失视野的短时滑行容限 (ms) */
    FAN_RUN_PERMILLE = 350,     /* 负压风机目标占空比 (35%) */
    FAN_LEAD_MS = 450,          /* 发车时风机先行爬坡时间 (ms)，未满前禁止轮组出力 */
    MIN_BATTERY_CV = 720,       /* 最低允许电池电压 7.20 V */
    MAX_BATTERY_CV = 1260,      /* 最高允许电池电压 12.60 V */
    TRACE_CAPACITY = 64         /* 调试诊断环形缓冲深度 */
};

_Static_assert((int)BOARD_FRAME_WIDTH == (int)WIDTH &&
               (int)BOARD_FRAME_HEIGHT == (int)HEIGHT, "Camera grid mismatch");

/* ==================== 整车运行时状态与 RAM 分配 ==================== */

typedef struct {
    RouteControl route;
    RouteView view;
    WheelLoop wheel[2];
    int count[2];              /* 左右轮累计编码器里程（前进为正） */
    int duty[2];               /* 左右轮当前输出占空比 (‰) */
    int target[2];             /* 上一 5 ms 周期经整形后的轮速目标 (mrps) */
    int gravity_mg[3];         /* 静置阶段标定的三轴重力投影向量 (mg) */
    int bias_samples, quiet_samples, bias_sum, bias, yaw_cdps, filtered_yaw;
    int fan_ramp_ms, fan_duty;
    int settle_ms;             /* 直道稳态降速保持剩余时间 (ms) */
    unsigned guide_cut;        /* 非零表示本周期因 guide_limit() 超限切断轮速（对应原因码 1..4） */
    UpperHistory upper;        /* 双场上沿拟合连续性历史 */
    IconLog icon_log;          /* 印刷元件里程去重日志（不参与控制） */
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
static Pixel frame[BOARD_FRAME_BYTES]; /* 11,520 B 主帧图像缓冲 */
/* 供调试器在故障/停车后回读：每次视觉决策后及触发停机时写入一条记录 */
static volatile VehicleTrace trace[TRACE_CAPACITY];
static volatile uint32_t trace_count;
#ifdef __TASKING__
#pragma section all restore
#pragma section all "cpu1_dsram"
#endif
static Pixel next_frame[BOARD_FRAME_BYTES]; /* 11,520 B 次场图像缓冲，借用空闲 CPU1 DSPR 控制 CPU0 内存 */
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

/* 紧急/终态停机：锁存故障码、硬件切断 PWM 与风机、复位局部出力状态并记录最后一条诊断帧 */
static void stop(Vehicle *v, enum Fault fault)
{
    trip(&v->route, fault);
    board_drive_cut();
    v->duty[0] = v->duty[1] = v->fan_duty = 0;
    v->target[0] = v->target[1] = 0;
    v->fan_ramp_ms = 0;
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

/* ==================== 5 ms 轮速闭环、陀螺阻尼与目标整形 ==================== */

static void update_wheels(Vehicle *v, bool active, int delta[2], int dt, int cv, uint32_t now)
{
    RouteControl *route = &v->route;

    /* 在 5 ms 编码器周期内提前判断 APPROACH 达标并切入 PIVOT，消除视觉 55 ms 节拍滞后 */
    if (route->phase == APPROACH && !route->misses && route->age_ms <= 26000 &&
        sample_is_fresh(v->fresh_view_ms, now, LOST_LINE_COAST_MS)) {
        int dl = v->count[0] - route->left0;
        int dr = v->count[1] - route->right0;
        if ((dl + dr) / 2 >= route->approach_count && abs_int(dl - dr) <= 4000)
            begin_left(route, v->count[0], v->count[1], cv);
    }

    /* 弯内按 5 ms 高频刷新滚动左转角速度与内外轮差速 */
    if (route->phase == PIVOT && (!route->misses || route->left_command || route->right_command))
        rolling_left(route, v->filtered_yaw, dt);

    /* 叠加陀螺仪阻尼与帧间已转航向补偿 */
    int goal[2] = {route->left_command, route->right_command};
    if (goal[0] || goal[1]) {
        const int damping = route->phase == PIVOT &&
                            route->heading_mdeg - route->pivot_start_mdeg > 50000 ? 6 : 2;
        int correction;
        if ((route->phase == STRAIGHT || route->phase == FINAL_LINE) && !route->misses) {
            /* 减去上一可用图像以来已经转过的角度，防止同一份老误差被反复执行一整个帧周期 */
            int rotated = clamp_int(route->heading_mdeg - route->guide_heading, -20000, 20000);
            correction = clamp_int((route->yaw_goal - v->filtered_yaw) / 20 - rotated / 18, -1000, 1000);
        } else {
            correction = clamp_int((route->yaw_goal - v->filtered_yaw) * damping / 100, -550, 550);
        }
        goal[0] = clamp_int(goal[0] - correction, 0, MAX_WHEEL_SPEED);
        goal[1] = clamp_int(goal[1] + correction, 0, MAX_WHEEL_SPEED);
    }

    /* 丢线桥接超限切断，以及图像老化期间的直道线性降速保护 */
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
        int cap_top = STRAIGHT_SPEED;
        int cap_floor = STRAIGHT_SPEED > 15000 ? 6000 : 1600;
        int slope_per_ms = STRAIGHT_SPEED > 15000 ? 150 : 40;
        int cap = clamp_int(cap_top - slope_per_ms * clamp_int(age - fresh_ms, 0, 200),
                            cap_floor, cap_top);
        if (goal[0] + goal[1] > 2 * cap) {
            goal[0] = clamp_int(cap + (goal[0] - goal[1]) / 2, 1, 2 * cap - 1);
            goal[1] = 2 * cap - goal[0];
        }
    }

    /* 发车前 450 ms 仅风机爬坡；风机满额后每次控制周期校验电气脉冲反馈 */
    if (!active || v->fan_duty < FAN_RUN_PERMILLE)
        goal[0] = goal[1] = 0;
    else if (!board_fan_signal_ok()) {
        stop(v, FAN_SIGNAL);
        return;
    }

    /* 对非零目标进行稳态和速限幅与对称加减速斜率限制 */
    if (goal[0] || goal[1]) {
        RouteView recent = v->view;
        if (!sample_is_fresh(v->fresh_view_ms, now, LOST_LINE_COAST_MS)) recent.valid = 0;
        shape_wheel_targets(goal, v->target, dt,
                            route->phase == STRAIGHT || route->phase == FINAL_LINE,
                            recent, v->filtered_yaw, &v->settle_ms);
    }

    /* 双轮独立 PI 闭环 + 轮间小幅平衡微调 + 堵转/反转保护 */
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

/* 5 ms 周期控制节拍：更新统计间隔、惯导、安全互锁、编码器累计与轮速输出 */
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

/* ==================== 55 ms 视觉采集、双场恢复与状态决策 ==================== */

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

    int sampled_heading = v->route.heading_mdeg; /* 锁存与图像采样时刻对应的车体航向 */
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

        /* 1. 主场基础巡线 + 轮廓/图标/出弯/遮挡分析 */
        s->paired_edges = vision_analyse(frame, &view, mode, s->phase != WAIT ? &icon : 0, 0);

        /* 2. 弯道末段发现元件包络时，必须由紧邻下一场图像交叉验证才可晋升为 MATCHING_FIELDS */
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

        /* 3. 直道丢失常规线时，先尝试基于 650ms / 8500 计数内历史锚点的双场断线/偏边恢复 */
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

        /* 4. 仍不足以全速直行时，尝试相邻两场无先验配对（贯通茎/断线/上沿列/上沿拟合） */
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

        /* 5. 更新直道锚点历史；对称元件远端窄茎在直道无横臂时提升为 COMPONENT_STEM */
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

/* ==================== 应用初始化与主循环 ==================== */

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
    for (;;) { /* 终态保持锁死直至系统复位 */ }
}
