/**
 * @file vehicle_app.c
 * @brief 双核协同整车调度器：CPU0 2/5 ms 惯导/轮速/照片路线闭环 + CPU1 视觉采集/路口/出弯提取 + 无锁邮箱。
 *
 * 数据流（双核解耦）：
 *   - CPU1 (vehicle_vision_run / step)：board_camera -> vision / vision_features -> VisionMailbox
 *   - CPU0 (vehicle_app_run / control_tick)：IMU / Encoder -> ControlHintMailbox / route_plan -> motion_targets -> motion_drive -> board_drive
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
#include "../control/route_plan.h"
#include "../control/vision.h"
#include "../control/vision_features.h"
#include "../control/wheel_speed.h"
#include "../control/motion_servo.h"
#include "../control/fast_route.h"

#include "../control/pose_history.h"

#include <math.h>
#ifndef MYGO_FAST_PLAN_MODE
#define MYGO_FAST_PLAN_MODE 0
#endif
#if MYGO_FAST_PLAN_MODE == 4
#define FAST_WAIT_TEXT "V37 5.0 WAIT S3 "
#if defined(__TASKING__) && MYGO_ENABLE_IPS
#include "zf_device_ips114.h"
#include "zf_driver_gpio.h"
#include "zf_driver_spi.h"

/* Match the driver's rotated window offsets and the panel's MADCTL. */
static void rotate_ips_180(void)
{
    ips114_set_dir(IPS114_CROSSWISE_180);
    IPS114_CS(0);
    IPS114_DC(0);
    spi_write_8bit(IPS114_SPI, 0x36);
    IPS114_DC(1);
    spi_write_8bit(IPS114_SPI, 0xC0);
    IPS114_CS(1);
    ips114_clear();
}
#endif
#elif MYGO_FAST_PLAN_MODE == 3
#define FAST_WAIT_TEXT "V19 3.0 WAIT S3 "
#else
#define FAST_WAIT_TEXT "R8 2.5 WAIT S3  "
#endif
#ifndef MYGO_STRAIGHT_2M_TEST
#define MYGO_STRAIGHT_2M_TEST 0
#endif
#ifndef MYGO_STEP_BRAKE_TEST
#define MYGO_STEP_BRAKE_TEST 0
#endif
#ifndef MYGO_ARC90_TEST
#define MYGO_ARC90_TEST 0
#endif
#define BRAKE_PROFILE (MYGO_STEP_BRAKE_TEST || MYGO_VISION_PROBE_TEST)
#define USE_CAMERA (!BLIND_TEST || MYGO_VISION_PROBE_TEST)
#define LIMIT_TEST (BRAKE_PROFILE || MYGO_ARC90_TEST)
#define BLIND_TEST (MYGO_STRAIGHT_2M_TEST || LIMIT_TEST)
_Static_assert(MYGO_STRAIGHT_2M_TEST + MYGO_STEP_BRAKE_TEST + MYGO_ARC90_TEST + MYGO_VISION_PROBE_TEST <= 1,
               "select one blind experiment");
#ifndef MYGO_BRAKE_TRIGGER_MM
#define MYGO_BRAKE_TRIGGER_MM 1000
#endif
#ifndef MYGO_ARC_LEAD_MM
#define MYGO_ARC_LEAD_MM 600
#endif
#ifndef MYGO_ARC_SPEED_MM_S
#define MYGO_ARC_SPEED_MM_S 1500
#endif
#if MYGO_VISION_PROBE_TEST
#define BLIND_WAIT_TEXT "Probe WAIT S3"
#elif MYGO_STEP_BRAKE_TEST
#define BLIND_WAIT_TEXT "Brake WAIT S3"
#elif MYGO_ARC90_TEST
#define BLIND_WAIT_TEXT "Arc90 WAIT S3"
enum ArcStage { ARC_LEAD, ARC_TURN, ARC_EXIT, ARC_BRAKE, ARC_HOLD };
enum { ARC_RECENTER_MM = 120, ARC_EXIT_LIMIT_MM = 1000 };
#else
#define BLIND_WAIT_TEXT "2m WAIT S3"
#endif

#ifdef __TASKING__
#include "IfxStm.h"
#endif

enum {
    VISION_INTERVAL_MS = MYGO_VISION_INTERVAL_MS, /* 视觉决策最小间隔 (ms)：低速 55 ms / 高速 12 ms */
    PHOTO_MAX_OBSERVATION_MS = 175,               /* 照片观测最大可信延迟上限 (ms) */
    PHOTO_MAX_FIELD_GAP_MS = 35,                  /* 连续双场滑动配对允许的最大场间间隔 (ms) */
    CAMERA_WAIT_MS = 100,                         /* 等待单次采图完成的超时容限 (ms) */
    IMU_MAX_AGE_MS = 220,                         /* IMU 数据新鲜度上限 (ms) */
    VIEW_MAX_AGE_MS = 450,                        /* 轮组驱动期间允许的最长视觉滞后 (ms)，超时触发 DRIVE_EXPIRED */
    FAN_RUN_PERMILLE = MYGO_FAN_PERMILLE,                       /* 负压风机目标占空比 (35%) */
    FAN_LEAD_MS = 450,                            /* 发车时风机先行爬坡时间 (ms)，未满前禁止轮组出力 */
    MIN_BATTERY_CV = 720,                         /* 最低允许电池电压 7.20 V */
    MAX_BATTERY_CV = 1260,                        /* 最高允许电池电压 12.60 V */
    TILT_MIN_PROJ_MG = 650,                       /* 沿标定重力方向最小加速度投影阈值 (~49.5° 倾角) */
    TILT_HOLD_MS = 120,                           /* 姿态倾仰/翘头保护连续触发时长阈值 (ms) */
    TRACE_CAPACITY = (BLIND_TEST || MYGO_FAST_ROUTE) ? 360 : 40                           /* 调试诊断环形缓冲深度 */
};

#if BLIND_TEST
/* Accelerometer range is ±8 g. Full-range gyro readings need 32 bits in cdps. */
typedef struct {
    int16_t proj_mg, accel_x_mg, accel_y_mg, accel_z_mg;
    int gyro_x_cdps, gyro_y_cdps;
} BrakeImuSample;
#endif

_Static_assert((int)BOARD_FRAME_WIDTH == (int)WIDTH &&
               (int)BOARD_FRAME_HEIGHT == (int)HEIGHT, "Camera grid mismatch");

/* ==================== 整车运行时状态、视觉从核状态与 RAM 分配 ==================== */

typedef struct {
    RouteControl route;
    RoutePlanState plan;
    MotionServo servo;
#if MYGO_FAST_ROUTE
    FastRoute fast;
    int fast_origin;
    float launch_x, launch_y;
    bool fast_event;
#endif
    int straight_origin[2], straight_distance_mm;
    uint32_t straight_trace_ms;
    int battery_min_cv, battery_max_cv, brake_start_mm, brake_start_speed_mm_s;
#if BLIND_TEST
    BrakeImuSample imu_sample;
#endif
#if LIMIT_TEST
    bool brake_hold;
    uint32_t brake_hold_start_ms;
#endif
#if LIMIT_TEST
    int settled_ms;
#endif
#if MYGO_ARC90_TEST
    uint32_t arc_start_ms;
    int arc_start_heading, exit_start_mm;
    enum ArcStage arc_stage;
#endif
    float powered_odo_correction; /* right-wheel equivalent counts */
    int heading_remainder;
    RouteView view;
    WheelLoop wheel[2];
    int count[2];              /* 左右轮累计编码器里程（前进为正） */
    int duty[2];               /* 左右轮当前输出占空比 (‰) */
    int target[2];             /* 上一控制周期经整形后的轮速目标 (mrps) */
    int gravity_mg[3];         /* 静置阶段标定的单位化三轴重力方向向量 (模长严格=1000 mg) */
    int gravity_acc[3], gyro_acc[3]; /* 128 拍静置标定批累计器，不污染已锁存的 gravity_mg/bias */
    int bias_samples, quiet_samples, bias_sum, bias, yaw_cdps, filtered_yaw;
    int fan_ramp_ms, fan_duty;
    int tilt_ms;               /* 持续倾仰/翘头累计时长 (ms) */
    PoseHistory photo_poses;   /* 96 槽时间戳位姿环（供相机曝光时刻位置对齐） */
    float lane_tangent_rad, lane_offset_m;
    int lane_capture_heading;
    uint32_t lane_capture_ms;
    bool have_lane_fit;
    RouteView photo_view;      /* 最近有效直道巡线视图 */
    uint32_t photo_start_ms, photo_view_ms, photo_line_ms, photo_gap_ms, photo_uncertainty_ms;
    enum RoutePhotoPhase photo_phase;
    enum RoutePhotoReason photo_reason;
    int photo_mean, photo_yaw_ref, photo_ports, photo_junction_row;
    int photo_exit_confirmations, photo_exit_step, photo_exit_near, photo_exit_far;
    float photo_corner_x, photo_corner_y;
    uint32_t photo_corner_sequence;
    int photo_corner_step;
    float corner_range_bias, previous_site_bias, exit_site_bias;
    uint32_t exit_site_ms;
    bool have_previous_site_bias;
    uint32_t last_tick, next_tick, last_decision, imu_ms, fresh_view_ms, frame_sequence, frames;
    uint32_t last_mbox_seq, reset_gen;
    uint32_t missed_slots, max_tick_gap_ms;
#if MYGO_VISION_PROBE_TEST || MYGO_FAST_ROUTE
    int junction_cx, junction_conf;
#endif
    bool imu_seen, camera_ready;
} Vehicle;

typedef struct {
#if MYGO_VISION_PROBE_TEST || MYGO_FAST_ROUTE
    uint32_t run_start_ms, snapshot_ms;
#endif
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
#if MYGO_VISION_PROBE_TEST || MYGO_FAST_ROUTE
    int16_t phase, fault, corners, near_x, far_x;
    int left, right, yaw_cdps, battery_cv;
#else
    int phase, fault, corners, near_x, far_x, left, right, yaw_cdps, battery_cv;
#endif
    int photo_phase, photo_reason, photo_mean, photo_yaw_ref, photo_ports, photo_junction_row;
    int target_mrps[2], requested_pwm[2], fan_pwm, route_step;
#if BLIND_TEST
    int count[2], heading_mdeg, distance_mm;
    int battery_min_cv, battery_max_cv, brake_start_mm, brake_start_speed_mm_s;
    BrakeImuSample imu_sample;
#if LIMIT_TEST
    bool brake_hold;
#endif
#endif
#if MYGO_VISION_PROBE_TEST
    int16_t view_valid, view_support, junction_cx, junction_conf;
    int vision_age_ms;
#endif
#if MYGO_FAST_ROUTE
    int heading_mdeg, distance_mm, battery_min_cv, anchor_odo_mm;
    int16_t speed_mm_s, step_idx, fast_phase, junction_conf;
    uint8_t brake_hold;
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
typedef struct {
    uint16_t ms, flags;
    int16_t delta[2], raw[6], pwm[2];
    uint16_t fan, cv;
    int32_t heading;
    int16_t speed[2], goal[2];  /* 0.01 rev/s */
    int32_t yaw_cdps, ref_mdeg_s;
} R8Row;
typedef struct {
    uint32_t seq;
    uint16_t ms, age, support_age, line_age;
    int16_t travel, anchor;
    int8_t near_x, far_x, cx, cy;
    uint8_t valid, support, ports, confidence, detected, accepted, phase, step, cap_step, usable, anchored, fresh;
} R8View;
_Static_assert(sizeof(R8Row)==48 && sizeof(R8View)==32 && WHEEL_PERIOD_MS==2, "R8 layout");
_Static_assert(MYGO_FAST_MAX_STEPS == 0 && (MYGO_FAST_PLAN_MODE == 1 || MYGO_FAST_PLAN_MODE == 2 ||
               MYGO_FAST_PLAN_MODE == 3 || MYGO_FAST_PLAN_MODE == 4) &&
               MYGO_FAST_SPEED_MM_S >= 500 && MYGO_FAST_SPEED_MM_S <= 5200, "R8e plan");
_Static_assert(MYGO_FINAL_28CORNER_STEP_COUNT < 64, "Mode 4 terminal step fits in six bits");
enum { RA=1110, RB=650, RC=320, RV=530 };
extern int16_t r8_raw[6];
static bool r8_fresh;
static int r8_cv;
static uint32_t nr, nv, dr, dv;
static uint32_t r8_last_ms;
static int r8_sum[2];
static unsigned r8_event;
volatile R8Row r8_a[RA];
volatile int r8_status[36];

/* 停车或故障后供调试器回读：耗时字段在 TC264 目标上为 STM 计数值，在主机模拟上为虚拟毫秒 */
volatile struct {
    uint32_t taken, published, consumed, sequence_gaps, heavy_frames;
    uint32_t take_max, vision_max, control_age_max_ms;
    uint32_t stm_ticks_per_ms;
    uint32_t take_hist_ms[33], vision_hist_ms[33], control_age_hist_ms[33];
} vision_timing;
#ifdef __TASKING__
#pragma section all restore
#pragma section all "cpu1_dsram"
#endif
volatile R8Row r8_b[RB];
static Pixel frame[BOARD_FRAME_BYTES];
static Pixel next_frame[BOARD_FRAME_BYTES];
static VisionWorker vision_worker;
#ifdef __TASKING__
#pragma section all restore
#pragma section all "probe_cpu1_psram"
#endif
volatile R8Row r8_c[RC];
volatile R8View r8_view[RV];
#ifdef __TASKING__
#pragma section all restore
#endif

#if MYGO_VISION_PROBE_TEST
#include <string.h>
typedef struct {
    uint32_t seq, cam_seq, observed_ms, age_ms;
    int distance_mm, speed_mm_s, near_x, far_x, view_valid, view_support;
    int junction_detected, junction_ports, junction_cx, junction_cy, junction_conf;
    int thresholds[3];
    Pixel pixels[BOARD_FRAME_BYTES];
} ProbeSnapshot;
/* Two banks keep the camera DMA ring and both cores' stacks intact. */
#ifdef __TASKING__
#pragma section all "cpu1_dsram"
#endif
static volatile ProbeSnapshot probe_shots[2];
#ifdef __TASKING__
#pragma section all restore
#pragma section all "probe_cpu1_psram"
#endif
static volatile ProbeSnapshot probe_far_shots[2];
#ifdef __TASKING__
#pragma section all restore
#endif
static volatile ProbeSnapshot *probe_slot(int i)
{
    return i < 2 ? &probe_shots[i] : &probe_far_shots[i-2];
}

static void probe_capture(VisionWorker *w, const ControlHint *h, const VisionPacket *p,
                          const Pixel *pixels, const int thresholds[3])
{
    uint32_t now = board_now_ms();
    bool waiting = h->phase == WAIT;
    if (waiting && probe_slot(0)->seq && now-w->snapshot_ms < 100u) return;
    if (!waiting && (h->phase != STRAIGHT || h->speed_mm_s < 800)) return;
    const int min_row[4] = {0,14,40,68}, fallback[4] = {350,550,750,950};
    for (int i=0; i<(waiting ? 1 : 4); ++i) {
        volatile ProbeSnapshot *s = probe_slot(i);
        if (!waiting) {
            bool at_distance = h->distance_mm >= fallback[i];
            bool eligible = i == 0 ? at_distance && p->view.valid :
                at_distance || (p->junction.detected && p->junction.cy >= min_row[i]);
            if (s->seq || !eligible) continue;
        }
        uint32_t seq = s->seq+1u;
        s->seq = 0;
        MYGO_DSYNC();
        s->cam_seq = p->cam_sequence;
        s->observed_ms = p->observed_ms;
        s->age_ms = now-p->observed_ms;
        s->distance_mm = h->distance_mm;
        s->speed_mm_s = h->speed_mm_s;
        s->near_x = p->view.near_x;
        s->far_x = p->view.far_x;
        s->view_valid = p->view.valid;
        s->view_support = p->view.support;
        s->junction_detected = p->junction.detected;
        s->junction_ports = p->junction.ports;
        s->junction_cx = p->junction.cx;
        s->junction_cy = p->junction.cy;
        s->junction_conf = p->junction.confidence;
        for (int k=0; k<3; ++k) s->thresholds[k]=thresholds[k];
        memcpy((void*)s->pixels,pixels,BOARD_FRAME_BYTES);
        MYGO_DSYNC();
        s->seq = seq ? seq : 1u;
        MYGO_DSYNC();
    }
    w->snapshot_ms = now;
}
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
    return lap_odo(v->count[0], v->count[1]) + (int)lroundf(v->powered_odo_correction);
}

/* 向调试环形缓冲写入一帧控制与视觉快照（仅在 CPU0 上调用） */
static void r8_sample(const Vehicle *v, uint32_t now)
{
    if (v->route.phase != WAIT && v->fast.count) {
        /* v15 survey: four step bits for indices 0..9 and terminal 10.
           Bits 7:8 encode WAIT/STRAIGHT/PARKED/FAULT as 0/1/2/3.
           V20: step 3:8, route 12:13, visual arc 14, ms high bit 15.
           Shared bits: phase 0:2, fresh 9, anchor 10, fault stop 11. */
#if MYGO_FAST_PLAN_MODE == 4
        const unsigned period_ms = MYGO_FAST_SPEED_MM_S < 1500 ? 45u :
                               (MYGO_FAST_SPEED_MM_S < 2400 ? 24u : 16u);
#else
        const unsigned period_ms = (MYGO_FAST_PLAN_MODE == 3 && MYGO_FAST_SPEED_MM_S < 1500) ? 12u : 4u;
#endif
        unsigned step = (unsigned)v->fast.step_idx;
#if MYGO_FAST_PLAN_MODE == 3 || MYGO_FAST_PLAN_MODE == 4
        unsigned route = v->route.phase == FAULT ? 3u : v->route.phase == PARKED ? 2u :
                         v->route.phase == STRAIGHT ? 1u : 0u;
#if MYGO_FAST_PLAN_MODE == 4
        unsigned route_step = (route << 12) | ((step & 63u) << 3);
#else
        unsigned route_step = (route << 7) | ((step & 15u) << 3);
#endif
#else
        if (step > 7u) step = 7u;
        unsigned route_step = (v->route.phase << 6) | (step << 3);
#endif
        unsigned event = v->fast.phase | route_step | (v->fast.anchored<<10) |
            (v->fast.fault_stopping<<11) |
#if MYGO_FAST_PLAN_MODE == 4
            (v->fast.arc_was_visual<<14) | (((now-v->photo_start_ms) & 0x10000u) >> 1);
#else
            (v->fast.corners<<12) | (v->fast.arc_was_visual<<15);
#endif
        if (!nr || now-r8_last_ms>=period_ms || r8_event!=event || v->route.phase>=PARKED) {
            r8_last_ms=now;
            r8_event=event;
            if (nr < RA+RB+RC) {
                volatile R8Row *w = nr<RA ? &r8_a[nr] :
                    (nr<RA+RB ? &r8_b[nr-RA] : &r8_c[nr-RA-RB]);
                w->ms=(uint16_t)(now-v->photo_start_ms);
                w->flags=(uint16_t)(event | (r8_fresh<<9));
                for (int i=0;i<6;++i) w->raw[i]=r8_raw[i];
                for (int i=0;i<2;++i) {
                    w->delta[i]=(int16_t)r8_sum[i];
                    w->pwm[i]=(int16_t)v->duty[i];
                    w->speed[i]=(int16_t)(v->wheel[i].speed/10);
                    w->goal[i]=(int16_t)(v->target[i]/10);
                }
                w->heading=v->route.heading_mdeg;
                w->fan=(uint16_t)v->fan_duty; w->cv=(uint16_t)r8_cv;
                w->yaw_cdps=v->yaw_cdps; w->ref_mdeg_s=v->photo_yaw_ref;
                MYGO_DSYNC();
                ++nr;
            } else ++dr;
            r8_sum[0]=r8_sum[1]=0;
        }
    }
    r8_status[0]=v->route.phase; r8_status[1]=v->route.fault;
    r8_status[2]=now; r8_status[3]=v->imu_ms;
    r8_status[4]=v->bias_samples; r8_status[5]=v->bias;
    r8_status[6]=v->route.press_state; r8_status[7]=r8_cv;
    r8_status[8]=v->duty[0]; r8_status[9]=v->duty[1];
    r8_status[10]=v->fan_duty; r8_status[11]=v->target[0]; r8_status[12]=v->target[1];
    r8_status[13]=nr; r8_status[14]=dr; r8_status[15]=v->battery_min_cv;
    r8_status[16]=nv; r8_status[17]=dv;
    r8_status[18]=v->fast.count ? vm_travel_mm(vehicle_odo(v),v->fast_origin) : 0;
    r8_status[19]=v->route.std_heading_mdeg; r8_status[20]=v->missed_slots;
    r8_status[21]=v->max_tick_gap_ms; r8_status[22]=v->gravity_mg[2];
    r8_status[23] = MYGO_FAST_PLAN_MODE == 4 ? 0x52380037 :
                    MYGO_FAST_PLAN_MODE == 3 ? 0x52380019 :
                    (MYGO_FAST_PLAN_MODE == 2 ? 0x5238000e : 0x52380012);
    r8_status[24]=v->frames; r8_status[25]=v->camera_ready; r8_status[26]=v->view.valid;
    r8_status[27]=v->route.fresh;
#if MYGO_FAST_PLAN_MODE == 4
    /* Before S3, report the compiled plan size. In motion, preserve the live index. */
    r8_status[28]=v->route.phase == WAIT ? MYGO_FINAL_28CORNER_STEP_COUNT : v->fast.step_idx;
#else
    r8_status[28]=v->fast.step_idx;
#endif
    r8_status[29]=v->fast.corners;
    r8_status[30]=v->fast.phase; r8_status[31]=v->fast.exit_mm; r8_status[32]=v->photo_start_ms;
    r8_status[33]=v->fast.fault_code; r8_status[34]=v->route.heading_mdeg; r8_status[35]=v->battery_max_cv;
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
        v->plan.step_idx,
#if MYGO_VISION_PROBE_TEST || MYGO_FAST_ROUTE
        v->photo_start_ms, v->straight_distance_mm,
        (int)lroundf(.5f * vm_ground_scale(.001f*v->fan_duty) *
            (v->wheel[0].speed*vm_roll(0) + v->wheel[1].speed*vm_roll(1))),
#if MYGO_FAST_ROUTE
        (uint8_t)v->fast.phase, v->fast.arc_prelook,
#else
        0u, false,
#endif
#endif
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
    v->servo = (MotionServo){0};
    v->fan_ramp_ms = 0;
    cpu0_shutdown = 1u;
    MYGO_DSYNC();
    publish_control_hint(v);
}

/* ==================== 2/5 ms 惯导采样与航向积分 ==================== */

/* 读取 IMU 六轴数据：WAIT 静置期自适应标定重力矢量与竖直轴陀螺零偏；运行期梯形积分更新航向角 */
static void update_inertial(Vehicle *v, bool active)
{
    int accel_mg[3], gyro_cdps[3];
    if (!board_imu_sample(accel_mg, gyro_cdps)) return;
    r8_fresh = true;

    uint32_t now = board_now_ms();
    bool key_busy = board_key_pressed() || v->route.press_state >= 2;
    bool quiet = v->route.phase == WAIT && !key_busy &&
                 abs_int(v->wheel[0].speed) < 70 && abs_int(v->wheel[1].speed) < 70;
    int64_t norm2 = 0;
    for (int i = 0; i < 3; ++i) {
        norm2 += (int64_t)accel_mg[i] * accel_mg[i];
        if (abs_int(gyro_cdps[i]) > 80) quiet = false;
    }
    quiet = quiet && norm2 >= 850LL * 850LL && norm2 <= 1150LL * 1150LL;

    if (quiet) {
        for (int i = 0; i < 3; ++i) {
            v->gravity_acc[i] += accel_mg[i];
            v->gyro_acc[i] += gyro_cdps[i];
        }
        if (++v->quiet_samples == 128) {
            float gx = (float)v->gravity_acc[0] / 128.f;
            float gy = (float)v->gravity_acc[1] / 128.f;
            float gz = (float)v->gravity_acc[2] / 128.f;
            float mag = sqrtf(gx * gx + gy * gy + gz * gz);
            if (mag >= 850.f && mag <= 1150.f) {
                v->gravity_mg[0] = (int)lroundf(1000.f * gx / mag);
                v->gravity_mg[1] = (int)lroundf(1000.f * gy / mag);
                v->gravity_mg[2] = (int)lroundf(1000.f * gz / mag);
                int64_t gdot = (int64_t)v->gyro_acc[0] * v->gravity_mg[0] +
                               (int64_t)v->gyro_acc[1] * v->gravity_mg[1] +
                               (int64_t)v->gyro_acc[2] * v->gravity_mg[2];
                v->bias = (int)(gdot / 128000LL);
                v->bias_samples = 128;
            }
            v->quiet_samples = 0;
            v->bias_sum = 0;
            for (int i = 0; i < 3; ++i) v->gravity_acc[i] = v->gyro_acc[i] = 0;
        }
    } else {
        v->quiet_samples = 0;
        v->bias_sum = 0;
        for (int i = 0; i < 3; ++i) v->gravity_acc[i] = v->gyro_acc[i] = 0;
    }

    int64_t v_dot = 0, p_dot = 0;
    for (int i = 0; i < 3; ++i) {
        v_dot += (int64_t)gyro_cdps[i] * v->gravity_mg[i];
        p_dot += (int64_t)accel_mg[i] * v->gravity_mg[i];
    }
    int vertical = (int)(v_dot / 1000LL);
    int proj_mg = (int)(p_dot / 1000LL);
#if BLIND_TEST
    v->imu_sample = (BrakeImuSample){(int16_t)proj_mg, (int16_t)accel_mg[0],
        (int16_t)accel_mg[1], (int16_t)accel_mg[2], gyro_cdps[0], gyro_cdps[1]};
#endif
    int yaw = vertical - v->bias;
    uint32_t elapsed = now - v->imu_ms;
#if MYGO_FAST_ROUTE
    if (active && v->fast.phase == FAST_ARC && v->fast.direction != 0 &&
        !v->wheel[0].glitch_this_tick && !v->wheel[1].glitch_this_tick &&
        !v->wheel[0].glitch_streak && !v->wheel[1].glitch_streak &&
        v->wheel[0].speed >= 0 && v->wheel[1].speed >= 0) {
        float scale = vm_ground_scale(.001f * v->fan_duty);
        float w_enc_rad = (.001f * (float)v->wheel[1].speed * vm_roll(1) -
                           .001f * (float)v->wheel[0].speed * vm_roll(0)) *
                          scale / (2.f * car_model.half_track);
        int w_enc_cdps = (int)lroundf(w_enc_rad * (18000.f / 3.14159265f));
        int dir = v->fast.direction;
        int wm = dir * w_enc_cdps;
        int yi = dir * yaw;
        if (wm >= 15000 && yi < (wm * 3) / 4 && (wm - yi) >= 10000) {
            const int limit = (int)(1.35f * car_model.yaw_max * (18000.f / 3.14159265f));
            yaw = clamp_int(dir * wm, -limit, limit);
        }
    }
#endif
    /* Bound the final sample before it reaches both integration and the servo. */
    if (active && v->imu_seen && elapsed > 0 && elapsed <= 20u) {
        const int change = 18000 * (int)elapsed;
        yaw = clamp_int(yaw, v->yaw_cdps - change, v->yaw_cdps + change);
    }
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

/* ==================== 照片路线位姿对齐、直道 TD 巡线与弯口制动控制 ==================== */

static const float photo_counts_to_mm = 1000.f * VM_RIGHT_M_PER_COUNT;

/* 记录当前控制周期位姿样本至 96 槽位姿环 */
static void photo_record_pose(Vehicle *v, uint32_t now)
{
    pose_history_record(&v->photo_poses, now, vehicle_odo(v),
                        v->route.heading_mdeg, photo_counts_to_mm);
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

/* Each completed turn contributes at most once. Two independent corners must
 * agree before applying their common offset to a subsequent turn. */
static void photo_update_range_bias(Vehicle *v, uint32_t confirmed_ms)
{
    if (confirmed_ms && v->exit_site_ms == confirmed_ms && v->plan.photo.exit_confirmations >= 2 &&
        fabsf(v->exit_site_bias) <= PHOTO_CONFIRM_BAND_MM) {
        if (v->have_previous_site_bias &&
            fabsf(v->exit_site_bias-v->previous_site_bias) <= 2.f*PHOTO_RANGE_ERROR_MM)
            v->corner_range_bias = .5f*(v->exit_site_bias+v->previous_site_bias);
        v->previous_site_bias = v->exit_site_bias;
        v->have_previous_site_bias = true;
    } else {
        v->have_previous_site_bias = false;
    }
    v->exit_site_ms = 0;
}

/* 接收 CPU1 视觉观测：按拍摄时刻插值车体位姿，换算路口距与出弯走廊偏移后提交照片规划器 */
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
    const RouteStep *step = route_plan_current(&v->plan);
    /* In recovery the junction belongs to the following step (preview). */
    const RouteStep *candidate_step = step;
    if (v->photo_phase == PHOTO_RECOVERY && v->plan.step_idx+1 < v->plan.count)
        candidate_step = &v->plan.steps[v->plan.step_idx+1];
    if (obs.junction_range_mm && candidate_step &&
        (candidate_step->action == ROUTE_LEFT || candidate_step->action == ROUTE_RIGHT))
        obs.junction_range_mm = (int)lroundf(fmaxf(0.f, obs.junction_range_mm + v->corner_range_bias));
    float exit_site_delta = 0.f;
    PoseSample exit_pose;
    if (pkt->exit_bend == v->plan.step_idx + 1 && pkt->exit_sequence == obs.frame_seq &&
        v->photo_corner_sequence == v->plan.photo.corner_frame_seq && v->photo_corner_sequence &&
        v->photo_corner_step == v->plan.step_idx &&
        pkt->exit_stripe.far_support &&
        sample_is_fresh(pkt->exit_observed_ms, now, PHOTO_MAX_OBSERVATION_MS) &&
        photo_pose_at(v, pkt->exit_observed_ms, &exit_pose)) {
        const int tangent = photo_tangent(pkt->exit_stripe.near_x, pkt->exit_stripe.far_x);
        const int heading = pose_wrap_mdeg(exit_pose.heading_mdeg + tangent);
        const float direction = pose_radians(pose_wrap_mdeg(v->plan.photo.exit_heading_mdeg));
        const float theta = pose_radians(pose_wrap_mdeg(v->plan.photo.exit_heading_mdeg - exit_pose.heading_mdeg));
        const float dx = exit_pose.x_mm - v->photo_corner_x;
        const float dy = exit_pose.y_mm - v->photo_corner_y;
        const float across = dx * sinf(direction) - dy * cosf(direction);
        const float denom = cosf(theta);
        const float far_offset = denom > .80f
            ? (across + vision_ground_range_mm(58) * sinf(theta)) / denom : 1000.f;
        const ExitStripe *stripe = &pkt->exit_stripe;
        float measured = photo_left_mm(58, stripe->far_x);
        int node_column = stripe->far_x + (stripe->near_x-stripe->far_x)*(obs.junction.cy-58)/40;
        bool same_road = obs.junction_strong && (obs.junction.ports & PORT_UP) &&
                         abs_int(node_column-obs.junction.cx) <= vision_expected_width(obs.junction.cy) &&
                         route_photo_next_matches(&v->plan,&obs);
        bool visible_exit = v->photo_phase == PHOTO_RECOVERY && stripe->global_axis &&
                            stripe->far_support >= 24 && fabsf(measured) <= 150.f &&
                            abs_int(pose_wrap_mdeg(exit_pose.heading_mdeg-v->plan.photo.exit_heading_mdeg)) <= 10000 &&
                            (stripe->near_support || same_road);
        int axis_error = abs_int(pose_wrap_mdeg(heading - v->plan.photo.exit_heading_mdeg));
        /* Independent global fit; the route layer requires three far-only fields. */
        bool aligned_far = v->photo_phase == PHOTO_RECOVERY && stripe->global_axis &&
                           stripe->far_support >= 24 && fabsf(measured) <= 120.f &&
                           fabsf(measured - far_offset) <= COMPONENT_MAX_SIZE_MM &&
                           abs_int(pose_wrap_mdeg(exit_pose.heading_mdeg-v->plan.photo.exit_heading_mdeg)) <= 10000 &&
                           axis_error <= 10000;
        if (axis_error <= 15000 &&
            (fabsf(measured - far_offset) <= 45.f || visible_exit || aligned_far)) {
            obs.exit_far = 1;
            exit_site_delta = (measured-far_offset)*denom;
            obs.uncertainty_ms = pkt->exit_uncertainty_ms;
            obs.exit_near = pkt->exit_stripe.near_support > 0;
            obs.exit_heading_mdeg = heading;
            float speed = fmaxf(.35f,v->servo.forward);
            float angle = pose_radians(pose_wrap_mdeg(heading - v->route.heading_mdeg));
            float far_left = .001f*photo_left_mm(58,pkt->exit_stripe.far_x);
            obs.exit_yaw_ref_mdeg_s = pose_mdeg(vm_line_yaw(speed,far_left,angle,
                                                   .001f*vision_ground_range_mm(58)));
        }
    }
    /* Use the independently measured straight stripe as a second exit cue.
     * Only a current full near/far fit can qualify it during recovery. */
    if (!obs.exit_far && v->photo_phase == PHOTO_RECOVERY && pkt->view.valid == 1 &&
        pkt->view.support >= 36 && pkt->support_ms == pkt->observed_ms &&
        v->photo_corner_sequence && v->photo_corner_step == v->plan.step_idx) {
        int tangent = photo_tangent(pkt->view.near_x,pkt->view.far_x);
        int axis = pose_wrap_mdeg(pose.heading_mdeg + tangent);
        int exit = v->plan.photo.exit_heading_mdeg;
        float dx = pose.x_mm - v->photo_corner_x;
        float dy = pose.y_mm - v->photo_corner_y;
        float cross = dx*sinf(pose_radians(exit)) - dy*cosf(pose_radians(exit));
        float angle = pose_radians(pose_wrap_mdeg(exit-pose.heading_mdeg));
        float near_range = vision_ground_range_mm(98);
        float near_left = photo_left_mm(98,pkt->view.near_x);
        float projected = cross + near_range*sinf(angle);
        if (abs_int(pose_wrap_mdeg(exit-axis)) <= 12000 &&
            abs_int(pose_wrap_mdeg(exit-pose.heading_mdeg)) <= 12000 &&
            fabsf(near_left*cosf(angle)-projected) <= TRACK_LINE_WIDTH_MM*5.f) {
            obs.exit_far = obs.exit_near = 1;
            exit_site_delta = near_left*cosf(angle)-projected;
            obs.exit_heading_mdeg = axis;
            obs.exit_yaw_ref_mdeg_s = pose_mdeg(vm_line_yaw(v->servo.forward,.001f*near_left,
                pose_radians(pose_wrap_mdeg(axis-v->route.heading_mdeg)),.001f*near_range));
        }
    }
    /* The exit stripe independently measures the corner along the approach.
     * Use only a field that the route will actually confirm on this turn. */
    if (obs.exit_far && v->photo_phase == PHOTO_RECOVERY && step &&
        (step->action == ROUTE_LEFT || step->action == ROUTE_RIGHT)) {
        v->exit_site_ms = obs.captured_ms;
        v->exit_site_bias = v->corner_range_bias + (step->action==ROUTE_LEFT ? -exit_site_delta : exit_site_delta);
    }
    if (obs.junction_range_mm > 0) {
        const float theta = pose_radians(pose_wrap_mdeg(pose.heading_mdeg));
        const float left = photo_left_mm(obs.junction.cy, obs.junction.cx);
        obs.junction_x_mm = pose.x_mm + obs.junction_range_mm * cosf(theta) - left * sinf(theta);
        obs.junction_y_mm = pose.y_mm + obs.junction_range_mm * sinf(theta) + left * cosf(theta);
    }
    route_plan_submit_photo(&v->plan, &obs);
}

/* 计算当前车体相对已确认弯心的沿出口切向位移与横向偏距 (mm) */
static bool photo_corner_vector(const Vehicle *v, float *along, float *across)
{
    if (!v->photo_corner_sequence || v->photo_corner_sequence != v->plan.photo.corner_frame_seq ||
        v->photo_corner_step != v->plan.step_idx) return false;
    const float forward = pose_radians(pose_wrap_mdeg(v->plan.photo.exit_heading_mdeg));
    const float dx = v->photo_poses.x_mm - v->photo_corner_x;
    const float dy = v->photo_poses.y_mm - v->photo_corner_y;
    *along = dx * cosf(forward) + dy * sinf(forward);
    *across = dx * sinf(forward) - dy * cosf(forward);
    return true;
}

/* 根据出口惯导与弯心横偏投影 CPU1 应搜索的远近出口白线列位置 */
static void photo_exit_hint(Vehicle *v, bool looking, bool anchored, float across)
{
    v->photo_exit_step = 0;
    const int err = pose_wrap_mdeg(v->plan.photo.exit_heading_mdeg - v->route.heading_mdeg);
    if (!looking || !anchored || abs_int(err) > 24000) return;
    const float direction = pose_radians(err);
    const float slope = tanf(direction);
    const float offset = across / cosf(direction);
    v->photo_exit_near = STRAIGHT_CENTRE_X - (int)lroundf((offset + vision_ground_range_mm(98) * slope) *
                                                         vision_expected_width(98) / TRACK_LINE_WIDTH_MM);
    v->photo_exit_far = STRAIGHT_CENTRE_X - (int)lroundf((offset + vision_ground_range_mm(58) * slope) *
                                                        vision_expected_width(58) / TRACK_LINE_WIDTH_MM);
    v->photo_exit_step = v->plan.step_idx + 1;
}

/* Visual angles are evaluated at the field timestamp. Gyro rate feedback runs
 * in the faster motion loop. No derivative is taken across camera frames. */
static int photo_line_ref(Vehicle *v, bool valid, float speed)
{
    int heading_error = pose_wrap_mdeg(v->route.std_heading_mdeg - v->route.heading_mdeg);
    if (!valid || v->photo_phase == PHOTO_PIVOT || v->photo_phase == PHOTO_RECOVERY)
        return clamp_int(3 * heading_error,-55000,55000);
    int measured_row = v->photo_view.valid == PAIRED_FAR ? 58 : 98;
    if (!v->have_lane_fit || v->lane_capture_ms != v->photo_view_ms) {
        PoseSample shot;
        v->lane_capture_heading = photo_pose_at(v,v->photo_view_ms,&shot)
            ? shot.heading_mdeg : v->route.heading_mdeg;
        v->lane_tangent_rad = pose_radians(photo_tangent(v->photo_view.near_x,v->photo_view.far_x));
        int measured_x = measured_row == 58 ? v->photo_view.far_x : v->photo_view.near_x;
        v->lane_offset_m = .001f*photo_left_mm(measured_row,measured_x);
        v->lane_capture_ms = v->photo_view_ms;
        v->have_lane_fit = true;
    }
    float tangent = v->lane_tangent_rad + pose_radians(pose_wrap_mdeg(v->lane_capture_heading-v->route.heading_mdeg));
    float heading = pose_radians(heading_error);
    tangent = heading + vm_bound(tangent-heading,-.16f,.16f)*.45f;
    return pose_mdeg(vm_line_yaw(speed,v->lane_offset_m,tangent,.001f*vision_ground_range_mm(measured_row)));
}

/* 照片路线主控周期决策：计算双帧确认带宽上限 + 无距离先验下的视距制动上限，并推进状态机 */
static void photo_control(Vehicle *v, uint32_t now, int dt, int goal[2])
{
    RouteControl *r = &v->route;
    if (now - v->photo_start_ms > 120000u) { stop(v, TIME_LIMIT); return; }
    if (now - v->fresh_view_ms > VIEW_MAX_AGE_MS) { stop(v, DRIVE_EXPIRED); return; }
    const bool line = v->photo_view.valid && sample_is_fresh(v->photo_view_ms, now, PHOTO_MAX_OBSERVATION_MS);
    if ((v->photo_phase == PHOTO_STRAIGHT || v->photo_phase == PHOTO_APPROACH || v->photo_phase == PHOTO_TERMINAL) &&
        now - v->photo_line_ms > 440u) { stop(v, NO_LINE); return; }
    float scale = vm_ground_scale(.001f * FAN_RUN_PERMILLE);
    float speed = .0005f * scale * (v->wheel[0].speed * vm_roll(0) + v->wheel[1].speed * vm_roll(1));
    int observe_limit = PHOTO_FALLBACK_MM_S;
    const RouteStep *step = route_plan_current(&v->plan);
    if (v->photo_gap_ms) {
        const unsigned elapsed = now - v->fresh_view_ms;
        const unsigned gap = v->photo_gap_ms > elapsed ? v->photo_gap_ms : elapsed;
        observe_limit = PHOTO_CONFIRM_BAND_MM * 1000 / (int)(2u * gap + v->photo_uncertainty_ms + 1u);
        if (step && step->action != ROUTE_STOP && step->dist_mm <= 0) {
            /* Keep the braking horizon within the prior 376 mm sight budget.
             * The hand push did not measure the distant preview row. */
            float room = .001f*(bound(vision_ground_range_mm(PHOTO_PREVIEW_ROW),0,376)-PHOTO_RANGE_ERROR_MM) - car_model.radius;
            int sight = (int)(1000.f * vm_brake_envelope(room,speed,vm_turn_speed(),
                                  .001f*(gap+v->photo_uncertainty_ms)));
            if (observe_limit > sight) observe_limit = sight;
        }
    }
    if (!line && observe_limit > PHOTO_FALLBACK_MM_S) observe_limit = PHOTO_FALLBACK_MM_S;
    int scaled_mrps = STRAIGHT_SPEED * MYGO_SPEED_SCALE_PERMILLE / 1000;
    float along = 0.f, across = 0.f;
    const bool anchored = photo_corner_vector(v, &along, &across);
    const RoutePhotoInput input = {
        .now_ms = now,
        .odo = vehicle_odo(v),
        .heading_mdeg = r->heading_mdeg,
        .yaw_mdeg_s = v->yaw_cdps * 10,
        .yaw_valid = sample_is_fresh(v->imu_ms, now, 35u),
        .speed_mm_s = (int)lroundf(1000.f*speed),
        .cruise_mm_s = (int)(scaled_mrps * .5f*(vm_roll(0)+vm_roll(1))*scale),
        .observe_limit_mm_s = observe_limit,
        .line_yaw_ref_mdeg_s = photo_line_ref(v, line, speed),
        .exit_progress_valid = anchored,
        .exit_progress_mm = (int)lroundf(along),
        .line_valid = line,
    };
    const RoutePhotoCommand cmd = route_plan_tick_photo(&v->plan, &input);
    if (v->plan.photo.corner_frames && v->plan.photo.corner_frame_seq != v->photo_corner_sequence) {
        v->photo_corner_x = v->plan.photo.corner_x_mm;
        v->photo_corner_y = v->plan.photo.corner_y_mm;
        v->photo_corner_sequence = v->plan.photo.corner_frame_seq;
        v->photo_corner_step = v->plan.step_idx;
    }
    v->photo_phase = cmd.phase;
    v->photo_reason = cmd.reason;
    v->photo_mean = cmd.mean_mm_s;
    v->photo_yaw_ref = cmd.yaw_ref_mdeg_s;
    v->photo_exit_confirmations = cmd.exit_confirmations;
    const bool turn_completed = r->corners != v->plan.photo.completed_turns;
    if (turn_completed) {
        /* The same tick may already report the next junction. Carry the
         * observed line time across every accepted turn, exactly once. */
        uint32_t observed = v->plan.photo.exit_capture_ms;
        photo_update_range_bias(v, observed);
        if (line && (int32_t)(v->photo_view_ms - observed) > 0)
            observed = v->photo_view_ms;
        if ((int32_t)(observed - v->photo_line_ms) > 0)
            v->photo_line_ms = observed;
        v->photo_exit_step = 0;
    }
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
    if (turn_completed || cmd.reason == PHOTO_REASON_EXIT_CONFIRMED || cmd.reason == PHOTO_REASON_STRAIGHT_PASSED ||
        cmd.phase == PHOTO_RECOVERY)
        r->std_heading_mdeg = cmd.exit_heading_mdeg;
    if (cmd.phase == PHOTO_PIVOT) r->turn_dir = v->plan.photo.direction;
    r->corners = v->plan.photo.completed_turns;
    const bool have_corner = photo_corner_vector(v, &along, &across);
    photo_exit_hint(v, cmd.phase == PHOTO_PIVOT || cmd.phase == PHOTO_RECOVERY, have_corner, across);
    r->yaw_goal = cmd.yaw_ref_mdeg_s / 10;
    if (v->fan_ramp_ms >= FAN_LEAD_MS && cmd.phase < PHOTO_PARKED) {
        float yaw = input.yaw_valid ? pose_radians(input.yaw_mdeg_s) : 0.f;
        motion_targets(&v->servo,.001f*cmd.mean_mm_s,pose_radians(cmd.yaw_ref_mdeg_s),
                       yaw,cmd.phase == PHOTO_PIVOT,scale,.001f*MAX_WHEEL_SPEED,.001f*dt,goal);
    }
    r->left_command = goal[0];
    r->right_command = goal[1];
}

/* ==================== 2/5 ms 轮速观测、斜率整形与底盘 PWM 分配 ==================== */

/* Blind straight. The finish is measured in wheel travel. Convert remaining
 * travel and observed speed to ground units for the common braking envelope. */
static void straight_control(Vehicle *v, uint32_t now, int dt, const int delta[2], int goal[2])
{
    float left = (v->count[0] - v->straight_origin[0]) * VM_LEFT_M_PER_COUNT;
    float right = (v->count[1] - v->straight_origin[1]) * VM_RIGHT_M_PER_COUNT;
    float distance = .5f * (left + right);
    v->straight_distance_mm = (int)lroundf(1000.f * distance);
#if MYGO_ARC90_TEST
    /* The deadline includes the fan hold. */
    if (now - v->photo_start_ms >= 5000u) { stop(v, TIME_LIMIT); return; }
#endif
#if LIMIT_TEST
    if (v->brake_hold) {
        if (now - v->brake_hold_start_ms >= 400u) {
            v->brake_hold = false;
            enter_phase(&v->route,PARKED,v->count[0],v->count[1]);
        }
        return; /* zero wheel goals; control_tick continues to supervise the fan and IMU */
    }
#endif
#if MYGO_ARC90_TEST
    /* The outer wheel travels farther by track width times turn angle. */
    float yaw_travel = v->brake_start_mm < 0 ? 0.f :
        2.f * car_model.half_track * pose_radians(v->route.heading_mdeg - v->arc_start_heading);
#else
    float yaw_travel = 0.f;
#endif
    if (fabsf((right-left)-yaw_travel) > .20f || left < -.06f || right < -.06f) {
        stop(v, DISTANCE);
        return;
    }
#if MYGO_ARC90_TEST
    int turned = v->route.heading_mdeg - v->arc_start_heading;
    if (v->arc_stage == ARC_TURN && (turned < -15000 || turned > 115000)) {
        stop(v, TURN_LIMIT);
        return;
    }
    bool straight_heading = v->arc_stage != ARC_TURN;
    int heading_limit = v->arc_stage >= ARC_EXIT ? 25000 : 20000;
#else
    bool straight_heading = true;
    int heading_limit = 20000;
#endif
    if (straight_heading && abs_int(v->route.heading_mdeg - v->route.std_heading_mdeg) > heading_limit) {
        stop(v, WRONG_WAY);
        return;
    }
#if !MYGO_ARC90_TEST
    unsigned timeout = BRAKE_PROFILE ? 6000u : 7000u;
    if (now - v->photo_start_ms >= timeout) { stop(v, TIME_LIMIT); return; }
#endif
    if (v->fan_ramp_ms < FAN_LEAD_MS) return;
    float scale = vm_ground_scale(.001f * v->fan_duty);
    float actual = .0005f * scale * (v->wheel[0].speed * vm_roll(0) + v->wheel[1].speed * vm_roll(1));
    float speed;
    int turning = 0;
    float turn_rate = 0.f;
#if LIMIT_TEST
    int trigger = BRAKE_PROFILE ? MYGO_BRAKE_TRIGGER_MM : MYGO_ARC_LEAD_MM;
    if (v->brake_start_mm < 0 && distance >= .001f*trigger) {
        v->brake_start_mm = v->straight_distance_mm;
        v->brake_start_speed_mm_s = (int)lroundf(1000.f*actual);
#if MYGO_ARC90_TEST
        v->arc_stage = ARC_TURN;
        v->arc_start_ms = now;
        v->arc_start_heading = v->route.heading_mdeg;
        turned = 0;
#endif
    }
    bool braking;
    bool distance_cut;
#if BRAKE_PROFILE
    braking = v->brake_start_mm >= 0;
    speed = braking ? 0.f : .001f*MYGO_BLIND_TARGET_MM_S;
    distance_cut = distance >= 2.600f;
#else
    speed = .001f*MYGO_ARC_SPEED_MM_S;
    if (v->arc_stage == ARC_TURN) {
        if (turned >= 85000) {
            v->arc_stage = ARC_EXIT;
            v->exit_start_mm = v->straight_distance_mm;
            v->route.std_heading_mdeg = v->arc_start_heading + 90000;
        } else {
            float rem = pose_radians(90000-turned);
            float ramp = vm_bound((now-v->arc_start_ms)/30.f,0.f,1.f);
            turn_rate = fminf(ramp*speed/car_model.radius,
                              fminf(sqrtf(2.f*car_model.yaw_decel*rem),12.f*rem));
            turning = 1;
        }
    }
    int exit_mm = v->straight_distance_mm - v->exit_start_mm;
    if (v->arc_stage == ARC_EXIT && exit_mm >= ARC_RECENTER_MM)
        v->arc_stage = ARC_BRAKE;
    braking = v->arc_stage == ARC_BRAKE;
    if (braking) speed = 0.f;
    distance_cut = braking && exit_mm >= ARC_EXIT_LIMIT_MM;
#endif
    /* Use both signed speeds from this encoder interval, before observer lag. */
    float v_left = delta[0] * VM_LEFT_M_PER_COUNT * (1000.f * scale / dt);
    float v_right = delta[1] * VM_RIGHT_M_PER_COUNT * (1000.f * scale / dt);
    bool slow = fmaxf(fabsf(v_left),fabsf(v_right)) <= .12f;
    v->settled_ms = braking && slow ? v->settled_ms + dt : 0;
    bool park = distance_cut || (braking &&
        (v->settled_ms >= 30 || (v_left < -.05f && v_right < -.05f)));
#else
    (void)delta;
    bool park = distance >= .001f * VM_BLIND_LENGTH_MM;
    float remaining = (.001f * (VM_BLIND_LENGTH_MM - VM_BLIND_END_MARGIN_MM) - distance) * scale;
    float creep = .001f * VM_BLIND_CREEP_MM_S;
    float envelope = vm_brake_envelope(remaining, fmaxf(actual,v->servo.forward), creep, .001f * dt);
    speed = fminf(.001f * MYGO_BLIND_TARGET_MM_S, envelope);
    if (v->brake_start_mm < 0 && envelope < .001f * MYGO_BLIND_TARGET_MM_S &&
        envelope <= fmaxf(v->servo.forward,actual) + car_model.accel * .001f * dt) {
        v->brake_start_mm = v->straight_distance_mm;
        v->brake_start_speed_mm_s = (int)lroundf(1000.f * actual);
    }
#endif
    if (park) {
        v->route.left_command = v->route.right_command = 0;
        v->photo_mean = v->photo_yaw_ref = 0;
#if LIMIT_TEST
#if MYGO_ARC90_TEST
        v->arc_stage = ARC_HOLD;
#endif
        v->brake_hold = true;
        v->brake_hold_start_ms = now;
#else
        enter_phase(&v->route,PARKED,v->count[0],v->count[1]);
#endif
        return;
    }
    int yaw_ref = turning ? pose_mdeg(turn_rate) : photo_line_ref(v, false, speed);
    v->photo_mean = (int)lroundf(1000.f * speed);
    v->photo_yaw_ref = yaw_ref;
    motion_targets(&v->servo, speed, pose_radians(yaw_ref), pose_radians(v->yaw_cdps * 10),
                   turning, scale, .001f * MAX_WHEEL_SPEED,
                   .001f * dt, goal);
#if LIMIT_TEST
    if (braking) {
        /* Heading correction may slow one wheel to zero, but must never
         * request a pivot after the forward ramp has reached standstill. */
        for (int i = 0; i < 2; ++i)
            if (goal[i] < 0 || v->servo.forward <= 0.f) goal[i] = 0;
    }
#endif
    v->route.left_command = goal[0];
    v->route.right_command = goal[1];
}

#if MYGO_FAST_ROUTE
static void fast_control(Vehicle *v, uint32_t now, int dt, const int delta[2], int goal[2])
{
    FastRoute *r = &v->fast;
    if (now-v->photo_start_ms > 120000u) { stop(v,TIME_LIMIT); return; }
    if (v->fan_ramp_ms < FAN_LEAD_MS) {
        v->photo_line_ms = now;
        return;
    }
    bool line = v->photo_view.valid && sample_is_fresh(v->photo_view_ms, now, 65u);
    float scale = vm_ground_scale(.001f*v->fan_duty);
    float speed = .0005f*scale*(v->wheel[0].speed*vm_roll(0)+v->wheel[1].speed*vm_roll(1));
    int line_ref = photo_line_ref(v,line,speed);
    bool exit_stripe = line && v->photo_view.valid == 1 && v->photo_view.support >= 30 &&
        (int32_t)(v->photo_view_ms-r->phase_ms) >= 0 &&
        abs_int(pose_wrap_mdeg(v->lane_capture_heading+pose_mdeg(v->lane_tangent_rad)-r->grid_heading)) <= 15000;
    FastInput in = {.now=now, .dt_ms=dt, .travel_mm=vm_travel_mm(vehicle_odo(v),v->fast_origin),
        .heading_mdeg=v->route.heading_mdeg, .speed=speed, .yaw_rate=pose_radians(v->yaw_cdps*10),
        .wheel_mps={delta[0]*VM_LEFT_M_PER_COUNT*scale*1000.f/dt,
                    delta[1]*VM_RIGHT_M_PER_COUNT*scale*1000.f/dt},
        .line_yaw=line_ref, .heading_yaw=photo_line_ref(v,false,speed),
        .yaw_cdps=v->yaw_cdps, .line_near_x=v->photo_view.near_x, .line_far_x=v->photo_view.far_x,
        .line_fresh=line, .exit_stripe=exit_stripe};
    if (r->step_idx < r->count && r->steps[r->step_idx].action == ROUTE_STOP) {
        float axis = pose_radians(pose_wrap_mdeg(r->grid_heading));
        float c = cosf(axis), s = sinf(axis);
        float dx = v->launch_x-v->photo_poses.x_mm, dy = v->launch_y-v->photo_poses.y_mm;
        in.finish_ahead_mm = dx*c+dy*s;
        in.finish_cross_mm = dy*c-dx*s;
    }
    enum FastPhase before = r->phase;
    if (before == FAST_STRAIGHT && now - v->photo_line_ms > 440u)
        fast_route_trigger_stop(r, &in, NO_LINE);
    FastTarget ref = fast_route_tick(r,&in);
    if (ref.fault) { stop(v,ref.fault); return; }
    v->route.std_heading_mdeg = r->grid_heading;
    v->route.corners = r->corners;
    v->plan.step_idx = r->step_idx;
    if (before == FAST_ARC && r->phase == FAST_EXIT_SETTLE) {
        if (r->arc_was_visual) v->photo_line_ms = now;
        v->photo_view.valid = 0;
    }
    v->photo_mean = (int)lroundf(ref.speed*1000.f);
    v->photo_yaw_ref = pose_mdeg(ref.yaw);
    float yaw = pose_radians(v->yaw_cdps*10);
    if (r->phase == FAST_PARKED) {
        if (r->fault_stopping) { stop(v, (enum Fault)r->fault_code); return; }
        enter_phase(&v->route,PARKED,v->count[0],v->count[1]);
    } else if (r->phase == FAST_STOP_BRAKE) {
        if (before != FAST_STOP_BRAKE) v->servo.brake_rate = 0.f;
        fast_stop_targets(&v->servo,yaw,scale,.001f*MAX_WHEEL_SPEED,.001f*dt,goal);
    } else if (r->phase != FAST_HOLD)
        motion_targets(&v->servo,ref.speed,ref.yaw,yaw,r->phase==FAST_ARC,
                       scale,.001f*MAX_WHEEL_SPEED,.001f*dt,goal);
    v->route.left_command = goal[0];
    v->route.right_command = goal[1];
}
#endif

static bool wheel_direction_fault(WheelLoop *w, int goal, int pwm, bool forward_only, int dt)
{
    int direction = pwm;
    if (goal >= 0 && pwm < 0 && w->speed > 0) direction = 0;
    else if (pwm && forward_only && goal > 0) direction = 1;
    wheel_record_target(w,direction,dt);
    w->rev_ms = !w->glitch_this_tick && direction && w->speed * w->sign < -2500
              ? clamp_int(w->rev_ms + dt, 0, 1000) : 0;
    return w->rev_ms >= 250 && w->sign_ms > 220;
}

/* Observe once, before wheel yaw fusion. Keep raw pulses in the diagnostic log. */
static void observe_wheels(Vehicle *v, int delta[2], int dt)
{
    const int cpr[2] = {LEFT_COUNTS_PER_REV, RIGHT_COUNTS_PER_REV};
    for (int i = 0; i < 2; ++i) {
        WheelLoop *w = &v->wheel[i];
        wheel_observe(w, delta[i], cpr[i], dt);
        if (w->glitch_this_tick) {
            int est = (int)((int64_t)w->speed * cpr[i] * dt / 1000000LL);
            if (w->sign > 0 && est < 0) est = 0;
            delta[i] = est;
        }
    }
}

static void update_wheels(Vehicle *v, bool active, int delta[2], int dt, int cv, uint32_t now)
{
    RouteControl *route = &v->route;
    int goal[2] = {0};
    if (active) {
#if MYGO_FAST_ROUTE
        fast_control(v, now, dt, delta, goal);
        (void)straight_control;
        (void)photo_control;
#else
        if (BLIND_TEST) straight_control(v, now, dt, delta, goal);
        else photo_control(v, now, dt, goal);
#endif
        if (route->phase == FAULT) return;
        if (route->phase >= PARKED) {
            board_drive_cut();
            v->duty[0] = v->duty[1] = v->fan_duty = 0;
            v->target[0] = v->target[1] = 0;
            v->servo = (MotionServo){0};
            return;
        }
    }
    /* 发车前 450 ms 仅风机爬坡；风机就绪后每次控制周期校验电气脉冲反馈 */
    if (!active || v->fan_ramp_ms < FAN_LEAD_MS)
        goal[0] = goal[1] = 0;
    /* 在风机起转爬坡阶段完成首次电气脉冲核验，早于左右轮驱动放行 */
    if (active && v->fan_duty >= FAN_RUN_PERMILLE / 2 && !board_fan_signal_ok()) {
        stop(v, FAN_SIGNAL);
        return;
    }

    int previous_total = abs_int(v->duty[0]) + abs_int(v->duty[1]);
    for (int i = 0; i < 2; ++i) {
        v->target[i] = goal[i];
        v->duty[i] = 0;
        if (!active) wheel_record_target(&v->wheel[i],0,dt);
    }
    if (!active) return;

    /* 按实测 0.8 V / 总占空比压降模型对双轮总占空比做增量预算限流，防止拉低电压误触 7.20 V 停驱 */
    int budget = clamp_int(previous_total + (cv - 738) * 12, 0, 2 * RUN_DUTY_LIMIT);
    if (v->fan_ramp_ms >= FAN_LEAD_MS) {
        const int measured[2] = {v->wheel[0].speed, v->wheel[1].speed};
#if MYGO_FAST_ROUTE
        if (v->fast.phase != FAST_HOLD && !v->fast.settled_ms)
#elif LIMIT_TEST
        if (!v->settled_ms && !v->brake_hold)
#endif
            motion_drive(&v->servo,goal,measured,.01f*cv,.001f*budget,.001f*dt,v->duty);
    }
    /* 按偏航分配与电压限流后实际下发的占空比判定堵转 */
    for (int i = 0; i < 2; ++i) {
        WheelLoop *wheel = &v->wheel[i];
        if (wheel_direction_fault(wheel,goal[i],v->duty[i],v->servo.forward_only,dt)) {
            stop(v, WRONG_WAY);
            return;
        }
        wheel->stall_ms = abs_int(goal[i]) >= 400 && abs_int(wheel->speed) < 130 && v->duty[i]*wheel->sign >= 140
                          ? wheel->stall_ms + dt : 0;
        if (wheel->stall_ms > 700) { stop(v, NO_PROGRESS); return; }
    }
    if (v->fan_ramp_ms < FAN_LEAD_MS) {
        v->fan_ramp_ms = clamp_int(v->fan_ramp_ms + dt, 0, FAN_LEAD_MS);
        v->fan_duty = v->fan_ramp_ms * FAN_RUN_PERMILLE / FAN_LEAD_MS;
    } else {
        v->fan_duty += clamp_int(FAN_RUN_PERMILLE - v->fan_duty, -2 * dt, 2 * dt);
    }
    if (!board_drive_apply(v->duty[0], v->duty[1], v->fan_duty))
        stop(v, board_drive_expired() ? DRIVE_EXPIRED : MOTOR_CLOCK);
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
    int delta[2];
    board_encoder_delta(delta);
    r8_sum[0] += delta[0]; r8_sum[1] += delta[1];
    observe_wheels(v, delta, dt);
    update_inertial(v, active);
    v->filtered_yaw += (v->yaw_cdps - v->filtered_yaw) / 4;
    uint32_t checked = board_now_ms();
    int cv = 0;
    if (active) {
        r8_cv = cv = board_battery_cv();
        if (BLIND_TEST || MYGO_FAST_ROUTE) {
            if (cv < v->battery_min_cv) v->battery_min_cv = cv;
            if (cv > v->battery_max_cv) v->battery_max_cv = cv;
        }
        if (board_drive_expired() || (!BLIND_TEST && !MYGO_FAST_ROUTE && (v->duty[0] || v->duty[1]) &&
            !sample_is_fresh(v->fresh_view_ms, checked, VIEW_MAX_AGE_MS))) { stop(v, DRIVE_EXPIRED); return; }
        if (board_key_pressed()) { stop(v, KEY_STOP); return; }
        if (!imu_ready(v, checked)) { stop(v, IMU_LOST); return; }
        if (v->tilt_ms >= TILT_HOLD_MS) { stop(v, TILT_LIMIT); return; }
        if (cv < MIN_BATTERY_CV || cv > MAX_BATTERY_CV) { stop(v, VOLTAGE); return; }
    }
    if (!BLIND_TEST && active && v->fan_ramp_ms >= FAN_LEAD_MS) {
        float raw = .5f*(delta[0]*(VM_LEFT_M_PER_COUNT/VM_RIGHT_M_PER_COUNT) + delta[1]);
        v->powered_odo_correction += raw * (vm_ground_scale(.001f*v->fan_duty)-1.f);
    }
    v->count[0] += delta[0];
    v->count[1] += delta[1];
    if (BLIND_TEST && v->route.phase == WAIT) {
        r8_cv = cv = board_battery_cv();
        route_start_key(&v->route, imu_ready(v, checked) && cv >= MIN_BATTERY_CV &&
                        cv <= MAX_BATTERY_CV, board_key_pressed(), dt);
        if (v->route.phase == STRAIGHT) {
            v->battery_min_cv = v->battery_max_cv = cv;
            v->brake_start_mm = -1;
#if MYGO_ARC90_TEST
            v->arc_stage = ARC_LEAD;
            v->exit_start_mm = 0;
#endif
#if LIMIT_TEST
            v->brake_hold = false;
            v->settled_ms = 0;
#endif
            v->straight_origin[0] = v->count[0];
            v->straight_origin[1] = v->count[1];
            v->photo_start_ms = v->straight_trace_ms = checked;
            v->route.std_heading_mdeg = v->route.heading_mdeg;
#if MYGO_VISION_PROBE_TEST
            v->frames = v->frame_sequence = v->photo_view_ms = 0;
            v->view = (RouteView){0};
            v->photo_ports = v->photo_junction_row = v->junction_cx = v->junction_conf = 0;
            vision_timing.consumed = vision_timing.control_age_max_ms = 0;
            for (int i=0; i<33; ++i) vision_timing.control_age_hist_ms[i] = 0;
#endif
            nr=nv=dr=dv=0; r8_sum[0]=r8_sum[1]=0;
        }
    }
    if (!BLIND_TEST) photo_record_pose(v, checked);
    update_wheels(v, active, delta, dt, cv, checked);
    if (USE_CAMERA) publish_control_hint(v);
    if (BLIND_TEST && active && v->route.phase < PARKED &&
        checked - v->straight_trace_ms >= (LIMIT_TEST ? 10u : 20u)) {
        v->straight_trace_ms = checked;
    }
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

#if MYGO_VISION_PROBE_TEST || MYGO_FAST_ROUTE
    if (hint.run_start_ms != w->run_start_ms) {
        *w = (VisionWorker){0};
        w->reset_gen = hint.reset_gen;
        w->run_start_ms = hint.run_start_ms;
#if MYGO_VISION_PROBE_TEST
        for (int i=0; i<4; ++i) probe_slot(i)->seq=0;
#endif
        vision_timing.taken = vision_timing.published = vision_timing.sequence_gaps = 0;
        vision_timing.heavy_frames = vision_timing.take_max = vision_timing.vision_max = 0;
        for (int i=0; i<33; ++i)
            vision_timing.take_hist_ms[i] = vision_timing.vision_hist_ms[i] = 0;
        MYGO_DSYNC();
    }
#endif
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

#if MYGO_VISION_PROBE_TEST || MYGO_FAST_ROUTE
    if (captured && hint.run_start_ms && (int32_t)(older_observed-hint.run_start_ms)<0) return false;
#else
    (void)control_hint_read(&hint_mbox, &hint);
#endif
    int sampled_heading = hint.heading_mdeg;
    w->last_vision_ms = now;

    VisionPacket pkt = {0};
#if MYGO_VISION_PROBE_TEST || MYGO_FAST_ROUTE
    pkt.run_start_ms = hint.run_start_ms;
#endif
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
        if (has_next) {
            primary = new_pixels;
            secondary = old_pixels;
            pkt.observed_ms = latest_observed;
            pkt.support_ms = latest_observed;
            pkt.uncertainty_ms = latest_uncertainty;
        }
        int thresholds[3];
        int global = vision_frame_thresholds(primary, thresholds);
        RouteView view = {0, 48, 48, -1, -1, -1, 0, 0};
        int icon = 0;
        int dir = hint.turn_dir < 0 ? -1 : 1;
        int near_exit = !MYGO_FAST_ROUTE && hint.corners && hint.age_ms < 2000 &&
                        (hint.phase == STRAIGHT || hint.phase == FINAL_LINE);
        int late = hint.phase == PIVOT && ((hint.heading_mdeg - hint.pivot_start_mdeg) * dir) >= 75000;
        int follow = hint.phase == STRAIGHT || hint.phase == FINAL_LINE;
        int mode = ((hint.phase == PIVOT || near_exit) ? FIND_EXIT : 0) |
                   ((late || follow) ? FIND_COMPONENT : 0) |
                   ((follow && hint.exit_lock_ms > 0) ? FIND_FAR_ONLY : 0);

#if MYGO_FAST_ROUTE
        bool fast_in_arc = hint.phase == STRAIGHT && hint.fast_phase == FAST_ARC;
        bool fast_prelook = fast_in_arc && hint.fast_prelook;
#else
        const bool fast_in_arc = false, fast_prelook = false;
#endif
        if (fast_in_arc) {
            follow = 0;
            mode = 0;
            w->guide_tick = 0;
            w->gap_tick = 0;
            w->upper.samples = 0;
        }

        /* 1. 主场基础巡线 + 路口检测 + Far-to-Near 拟合 + 轮廓/出弯/遮挡分析 */
        view = vision_route_thresholds(primary, (mode & FIND_FAR_ONLY) != 0, thresholds, global, 0);
        if (hint.exit_bend) {
            pkt.exit_stripe = vision_exit_for_view(primary, hint.exit_near_hint, hint.exit_far_hint, thresholds, &view);
            pkt.exit_bend = hint.exit_bend;
            pkt.exit_observed_ms = has_next ? latest_observed : older_observed;
            pkt.exit_sequence = has_next ? latest_sequence : sequence;
            pkt.exit_uncertainty_ms = has_next ? latest_uncertainty : uncertainty;
        }
        if (MYGO_VISION_PROBE_TEST || (!fast_in_arc && (hint.phase == STRAIGHT || hint.phase == APPROACH)) ||
            fast_prelook || late)
            pkt.junction = vision_junction_thresholds(primary, &view, thresholds, PHOTO_PREVIEW_ROW, 0);
        int paired_edges = 0;
        if (!fast_in_arc && (!MYGO_CAMERA_CONTINUOUS || (mode & FIND_EXIT) || !cruise_stripe(view))) {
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
        if (follow && paired_edges == OBJECT_GUIDE && view.side_y < 0 && view.support < 35) {
            view.valid = COMPONENT_STEM;
            if (view.support < 22) view.support = 22;
        }

        /* Apply the same occlusion recovery at every route stage. The latest
           axis is measured at its own timestamp; the older field corroborates it.
           Route topology and exit-heading checks still decide which road to use. */
        if (!fast_in_arc && has_next && (!view.valid || view.valid == 2) && view.elbow_y < 0) {
            ExitStripe axis = vision_paired_far_axis(secondary, primary, thresholds);
            if (axis.far_support) {
                view.valid = PAIRED_FAR;
                view.near_x = axis.near_x;
                view.far_x = axis.far_x;
                view.support = axis.far_support;
                pkt.support_ms = pkt.observed_ms;
                if (hint.exit_bend && !pkt.exit_stripe.far_support)
                    pkt.exit_stripe = axis;
                if (!pkt.junction.detected && (hint.phase == STRAIGHT || hint.phase == APPROACH || late))
                    pkt.junction = vision_junction_thresholds(primary, &view, thresholds, PHOTO_PREVIEW_ROW, 0);
            }
        }

        w->frames++;
        if (hint.phase != WAIT)
            observe_icon(&w->icon_log, icon, hint.corners, odo, (int)w->frames);
        pkt.icon = icon;
        pkt.paired_edges = paired_edges;
        pkt.view = view;
#if MYGO_VISION_PROBE_TEST
        probe_capture(w,&hint,&pkt,primary,thresholds);
#endif
    }

    pkt.captured_ms = board_now_ms();
    if (captured) {
        uint32_t elapsed = vision_clock() - take_start - time_spent;
        if (elapsed > vision_timing.vision_max) vision_timing.vision_max = elapsed;
        const uint32_t ticks_per_ms = vision_timing.stm_ticks_per_ms ? vision_timing.stm_ticks_per_ms : 1u;
        const uint32_t work_ms = (MYGO_VISION_PROBE_TEST ? elapsed : elapsed + time_spent) / ticks_per_ms;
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
#if MYGO_VISION_PROBE_TEST
    if (!has_pkt || !pkt.captured || pkt.run_start_ms != v->photo_start_ms) return;
    v->frame_sequence = pkt.cam_sequence;
    ++v->frames;
    v->view = pkt.view;
    v->photo_ports = pkt.junction.ports;
    v->photo_junction_row = pkt.junction.cy;
    v->junction_cx = pkt.junction.cx;
    v->junction_conf = pkt.junction.confidence;
    v->photo_view_ms = pkt.observed_ms;
    uint32_t age_ms = board_now_ms()-pkt.observed_ms;
    if (age_ms > vision_timing.control_age_max_ms) vision_timing.control_age_max_ms=age_ms;
    ++vision_timing.control_age_hist_ms[age_ms < 32u ? age_ms : 32u];
    ++vision_timing.consumed;
    return;
#endif
#if MYGO_FAST_ROUTE
    if (has_pkt && pkt.run_start_ms != v->photo_start_ms) return;
#endif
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
    if (pkt.captured) {
        v->frame_sequence = pkt.cam_sequence;
        v->frames++;
    }

    int cv = board_battery_cv();
    if (v->route.phase==WAIT) r8_cv=cv;
    bool line_used=false;
    uint32_t decide_now = board_now_ms();
    bool pkt_fresh = pkt.captured && sample_is_fresh(pkt.completed_ms, decide_now, CAMERA_WAIT_MS + 40u);
    bool usable = pkt_fresh && (v->route.phase != WAIT || imu_ready(v, decide_now));
    bool view_fresh = usable && sample_is_fresh(pkt.support_ms, decide_now, PHOTO_MAX_OBSERVATION_MS) &&
                      sample_is_fresh(pkt.observed_ms, decide_now, PHOTO_MAX_OBSERVATION_MS);
    v->view = view_fresh ? pkt.view : (RouteView){0, 48, 48, -1, -1, -1, 0, 0};
#if !MYGO_FAST_ROUTE
    if (view_fresh) v->photo_view_ms = pkt.support_ms;
#endif

    int was_wait = v->route.phase == WAIT;
    if (was_wait)
        route_start_update(&v->route, v->view, usable, board_key_pressed(), cv,
                           dt > 10000 ? 10000 : (int)dt);
    if (usable && sample_is_fresh(pkt.support_ms, decide_now, PHOTO_MAX_OBSERVATION_MS)) {
#if MYGO_FAST_ROUTE
        PoseSample shot;
        bool stripe = (pkt.view.valid == 1 && pkt.view.support >= 14) ||
                      (pkt.view.valid == COMPONENT_STEM && pkt.view.support >= 16) ||
                      pkt.view.valid == 3 || pkt.view.valid == PAIRED_GAP;
        bool paired = pkt.view.valid == PAIRED_FAR && pkt.view.support >= 10 &&
                      pkt.view.far_x >= 16 && pkt.view.far_x <= 79;
        if (v->fast.phase != FAST_ARC &&
            (int32_t)(pkt.support_ms - v->fast.arc_end_ms) >= 0 && (stripe || paired)) {
            if (photo_pose_at(v, pkt.support_ms, &shot)) {
                int axis = shot.heading_mdeg + photo_tangent(pkt.view.near_x,pkt.view.far_x);
                if (fast_lane_usable(pkt.view, pose_wrap_mdeg(axis-v->fast.grid_heading))) {
                    line_used=true;
                    v->photo_line_ms = pkt.support_ms;
                    v->photo_view = pkt.view;
                    v->photo_view_ms = pkt.support_ms;
                    if (v->fast.phase == FAST_STRAIGHT && pkt.view.valid == 1 &&
                        pkt.view.support >= 45 &&
                        abs_int(pkt.view.near_x - pkt.view.far_x) <= 14) {
                        fast_route_align_grid(&v->fast, vm_travel_mm(shot.odo, v->fast_origin), axis);
                    }
                }
            }
        }
#else
        v->photo_view = pkt.view;
        v->photo_view_ms = pkt.support_ms;
        if (v->photo_view.valid && v->photo_phase != PHOTO_PIVOT && v->photo_phase != PHOTO_RECOVERY)
            v->photo_line_ms = pkt.support_ms;
#endif
    }
    if (pkt_fresh && pkt.gap_ms) {
        /* 相机交付延迟增大时立刻抬升间隔估计，帧率恢复后按 7/8 指数平滑回落 */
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
#if MYGO_FAST_ROUTE
        v->max_tick_gap_ms = 0u;
        v->missed_slots = 0u;
#if MYGO_FAST_PLAN_MODE == 1
        fast_route_init(&v->fast, MYGO_OUTER_CCW_PLAN, 5,
                        MYGO_FAST_MAX_STEPS, v->route.std_heading_mdeg, decide_now);
#elif MYGO_FAST_PLAN_MODE == 2
        fast_route_init(&v->fast, MYGO_OUTER_CW_PLAN, 5,
                        MYGO_FAST_MAX_STEPS, v->route.std_heading_mdeg, decide_now);
#elif MYGO_FAST_PLAN_MODE == 4
        fast_route_init(&v->fast, MYGO_FINAL_28CORNER_PLAN, MYGO_FINAL_28CORNER_STEP_COUNT,
                        MYGO_FAST_MAX_STEPS, v->route.std_heading_mdeg, decide_now);
#elif MYGO_FAST_PLAN_MODE == 3
        fast_route_init(&v->fast, MYGO_SURVEY_6CORNER_PLAN, MYGO_SURVEY_6CORNER_STEP_COUNT,
                        MYGO_FAST_MAX_STEPS, v->route.std_heading_mdeg, decide_now);
#else
        fast_route_init(&v->fast, MYGO_NUMBERED_PHOTO_PLAN, MYGO_NUMBERED_PHOTO_STEP_COUNT,
                        MYGO_FAST_MAX_STEPS, v->route.std_heading_mdeg, decide_now);
#endif
        v->launch_x = v->photo_poses.x_mm;
        v->launch_y = v->photo_poses.y_mm;
        v->fast_origin = vehicle_odo(v);
        v->battery_min_cv = v->battery_max_cv = cv;

        nr=nv=dr=dv=0; r8_sum[0]=r8_sum[1]=0;
        vision_timing.consumed = vision_timing.control_age_max_ms = 0;
        for (int i=0;i<33;++i) vision_timing.control_age_hist_ms[i]=0;
#else
        route_plan_init(&v->plan, MYGO_NUMBERED_PHOTO_PLAN, MYGO_NUMBERED_PHOTO_STEP_COUNT,
                        vehicle_odo(v), v->route.heading_mdeg);
#endif
    } else if (usable && v->route.phase > WAIT && v->route.phase < PARKED) {
#if MYGO_FAST_ROUTE
        (void)photo_accept_vision;
        PoseSample cap;
        if (sample_is_fresh(pkt.observed_ms,decide_now,PHOTO_MAX_OBSERVATION_MS) &&
            photo_pose_at(v,pkt.observed_ms,&cap)) {
            v->junction_conf = pkt.junction.confidence;
            if (fast_route_observe(&v->fast, pkt.photo_step, pkt.cam_sequence, pkt.observed_ms,
                                   vm_travel_mm(cap.odo,v->fast_origin), cap.heading_mdeg, pkt.junction)) {
        
            }
        }
#else
        photo_accept_vision(v, &pkt, decide_now);
#endif
    }
    if (usable && v->view.valid && !v->route.misses &&
        (v->route.phase == STRAIGHT || v->route.phase == FINAL_LINE))
        v->route.guide_heading = pkt.sampled_heading;
    if (pkt.captured && !was_wait && v->fast.count) {
        if (nv < RV) {
            volatile R8View *w=&r8_view[nv];
            w->seq=pkt.cam_sequence; w->ms=(uint16_t)(decide_now-v->photo_start_ms);
            w->age=(uint16_t)(decide_now-pkt.observed_ms);
            w->support_age=(uint16_t)(decide_now-pkt.support_ms);
            w->line_age=(uint16_t)(decide_now-v->photo_line_ms);
            w->travel=(int16_t)vm_travel_mm(vehicle_odo(v),v->fast_origin);
            w->anchor=(int16_t)v->fast.anchor_odo_mm;
            w->near_x=pkt.view.near_x; w->far_x=pkt.view.far_x;
            w->cx=pkt.junction.cx; w->cy=pkt.junction.cy;
            w->valid=pkt.view.valid; w->support=pkt.view.support;
            w->ports=pkt.junction.ports; w->confidence=pkt.junction.confidence;
            w->detected=pkt.junction.detected; w->accepted=line_used;
            w->phase=v->fast.phase; w->step=v->fast.step_idx; w->cap_step=pkt.photo_step;
            w->usable=usable; w->anchored=v->fast.anchored; w->fresh=view_fresh;
            MYGO_DSYNC();
            ++nv;
        } else ++dv;
    }
    if (pkt_fresh && !(MYGO_FAST_ROUTE && was_wait && v->route.phase != WAIT)) {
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
    if (!USE_CAMERA) return;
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
#if defined(__TASKING__) && MYGO_ENABLE_IPS && MYGO_FAST_PLAN_MODE == 4
    rotate_ips_180();
#endif
    if (!drive_ready) {
        stop(v, MOTOR_CLOCK);
    } else if (!board_io_init()) {
        stop(v, IMU_LOST);
    } else if (!USE_CAMERA) {
        board_display_status(BLIND_WAIT_TEXT, 0);
    } else {
        v->camera_ready = board_camera_init();
        if (!v->camera_ready) stop(v, NO_CAMERA);
        else board_display_status(FAST_WAIT_TEXT, 0);
    }
    uint32_t now = board_now_ms();
    if (v->route.phase>=PARKED) r8_sample(v,now);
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
        if ((int32_t)(now - v->next_tick) >= 0) {
            r8_fresh = false;
            control_tick(v, now);
            r8_sample(v,now);
        }
        if (USE_CAMERA && v->route.phase < PARKED) vision_tick(v, board_now_ms());
        if (v->route.phase == WAIT && now - last_display_ms >= 500u) {
            refresh_monitor(v, BLIND_TEST ? BLIND_WAIT_TEXT : (FAST_WAIT_TEXT), (uint8_t)((now / 2500u) & 1u), now);
            last_display_ms = now;
        }
    }
    cpu0_shutdown = 1u;
    MYGO_DSYNC();
    board_drive_cut();
    const char *end_status = v->route.phase == PARKED ? (LIMIT_TEST ? "Test DONE" : BLIND_TEST ? "2m DONE" : "Parked          ") : "Fault           ";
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
