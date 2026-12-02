/**
 * @file route_plan.h
 * @brief 通用表驱动路线执行引擎接口（同时兼容无场地先验的外圈表与复杂分支/十字路口表）。
 *
 * 设计目的：
 *   - 用数据驱动的 RouteStep 序列替代对特定转弯次数的硬编码；
 *   - 里程窗 (window_before_mm / window_after_mm) 在非路口元件区屏蔽误转弯，
 *     并在需要多次通过同一十字路口时依赖步骤索引与标准航向角区分分支。
 */
#ifndef MYGO_ROUTE_PLAN_H
#define MYGO_ROUTE_PLAN_H

#include "vision.h"

/* ==================== 路线步骤动作与段内元件标志 ==================== */
enum RouteAction {
    ROUTE_STRAIGHT = 0, /* 直穿当前路口或直道通过 */
    ROUTE_LEFT,         /* 左转 90° */
    ROUTE_RIGHT,        /* 右转 90° */
    ROUTE_STOP          /* 到达终点停车 */
};

enum RouteSegFlags {
    SEG_NONE = 0,
    SEG_GAP = 1,        /* 段内存在断口类元件（电容/开关/电池） */
    SEG_WIDE = 2,       /* 段内存在宽实心类元件（二极管/LED/可控硅） */
    SEG_ASYM = 4,       /* 段内存在斜线/非对称元件（三极管/开关斜刀） */
    SEG_NODE_PART = 8   /* 节点本体由三端元件（可控硅/三极管/MOS）构成 */
};

/* 单步路线规划条目 */
typedef struct {
    unsigned char action;         /* enum RouteAction */
    unsigned char expected_ports; /* 期望路口四边端口掩码 (PORT_DOWN/LEFT/UP/RIGHT) */
    unsigned char seg_flags;      /* enum RouteSegFlags */
    int dist_mm;                  /* 本段期望物理里程 (mm)；0 表示无先验，退化为纯视觉+拓扑 */
    int window_before_mm;         /* 允许提前触发视觉的负偏差窗口 (mm) */
    int window_after_mm;          /* 超过期望里程的容许/兜底窗口 (mm) */
    int target_heading_mdeg;      /* 动作完成后的标准目标航向 (0/90000/180000/270000 mdeg) */
    int cruise_rps;               /* 本段限速 (rev/s)；0 表示采用当前速度档默认巡航速 */
} RouteStep;

/* Photo stages run on the control tick. Angles and yaw rates are left-positive. */
#include <stdint.h>

enum RoutePhotoPhase {
    PHOTO_STRAIGHT = 0, PHOTO_APPROACH, PHOTO_PIVOT, PHOTO_RECOVERY,
    PHOTO_TERMINAL, PHOTO_PARKED, PHOTO_FAULT
};

enum RoutePhotoReason {
    PHOTO_REASON_NONE = 0, PHOTO_REASON_CANDIDATE, PHOTO_REASON_CANDIDATE_LOST,
    PHOTO_REASON_BRAKING_WINDOW, PHOTO_REASON_TURN_ENTER, PHOTO_REASON_TURN_SETTLED,
    PHOTO_REASON_TURN_LIMIT, PHOTO_REASON_EXIT_CONFIRMED, PHOTO_REASON_EXIT_LIMIT,
    PHOTO_REASON_STOP_REACHED, PHOTO_REASON_STOP_LIMIT, PHOTO_REASON_NO_STOP_DISTANCE,
    PHOTO_REASON_ROUTE_INVALID
};

typedef struct {
    uint32_t frame_seq, captured_ms, uncertainty_ms;
    int step_idx, capture_odo, capture_heading_mdeg;
    JunctionView junction;
    int junction_range_mm, junction_error_mm, junction_strong; /* nonpositive range is invalid */
    int exit_far, exit_near; /* qualified against local corridor; near requires measured support */
    int exit_heading_mdeg, exit_yaw_ref_mdeg_s; /* absolute tangent and relative steering correction */
} RoutePhotoObservation;

typedef struct {
    uint32_t now_ms;
    int odo, heading_mdeg, yaw_mdeg_s, yaw_valid;
    int speed_mm_s, cruise_mm_s, observe_limit_mm_s;
    int line_yaw_ref_mdeg_s;
    int exit_progress_valid, exit_progress_mm; /* projection along exit tangent from corner apex */
} RoutePhotoInput;

typedef struct {
    enum RoutePhotoPhase phase;
    enum RoutePhotoReason reason;
    int mean_mm_s, yaw_ref_mdeg_s, exit_heading_mdeg, exit_confirmations;
} RoutePhotoCommand;

typedef struct {
    enum RoutePhotoPhase phase;
    enum RoutePhotoReason reason;
    uint32_t phase_start_ms, corner_frame_seq;
    int phase_start_odo, corner_odo, exit_heading_mdeg;
    int origin_heading_mdeg, reference_heading_mdeg, pivot_start_heading_mdeg, direction;
    int pending, have_frame;
    RoutePhotoObservation observation;
    uint32_t last_frame_seq, last_capture_ms;
    int corner_frames, corner_strong, corner_error_mm, corner_capture_odo;
    uint32_t corner_capture_ms, corner_uncertainty_ms;
    int exit_have_history, exit_confirmations, exit_near;
    int exit_observed_heading_mdeg, exit_yaw_ref_mdeg_s;
    int exit_capture_odo;
    uint32_t exit_capture_ms, exit_uncertainty_ms;
    int next_brake;
    uint32_t next_brake_ms;
    int terminal_ready, terminal_origin_odo, terminal_projection_mm;
} RoutePhotoState;

/* 路线引擎运行时状态 */
typedef struct {
    const RouteStep *steps;
    int count;
    int step_idx;
    int step_start_odo;
    int step_start_heading_mdeg;
    int executing_turn;       /* 1=正在执行当前步骤的转向；0=处于直道巡航/寻口阶段 */
    int cand_frames;          /* 多帧单调下移确认计数器 */
    int last_cand_cy;         /* 上一确认帧的路口行号 cy */
    int finished;             /* 1=已完成全部步骤（达到 ROUTE_STOP） */
    RoutePhotoState photo;
} RoutePlanState;

/* 默认 4 弯外圈标准路线表（不绑定特定场地长度） */
extern const RouteStep MYGO_OUTER_LAP_PLAN[5];

/* 24 路标赛道纯视觉+正交航向通用表（根据赛场照片转向序列生成，不依赖实拍像素底图坐标） */
extern const RouteStep MYGO_NUMBERED_PHOTO_PLAN[23];

/* ==================== 路线引擎控制接口 ==================== */

/* 初始化路线规划器状态，记录起点编码器里程与初始航向 */
void route_plan_init(RoutePlanState *st, const RouteStep *steps, int count,
                     int start_odo, int start_heading_mdeg);

/* 判断当前里程是否处于当前步骤允许触发视觉转弯的窗口内 */
int route_plan_in_window(const RoutePlanState *st, int odo);

/* 获取当前步骤配置指针（越界或未初始化返回 NULL） */
const RouteStep *route_plan_current(const RoutePlanState *st);

/* 每帧调用：结合路口检测结果、当前里程和航向推进路线步骤。
 * 返回值：1=发生阶段跃迁（如触发转弯、转弯完成进入下一段、或到达终点）；0=保持不变。 */
int route_plan_update(RoutePlanState *st, const JunctionView *jv, int odo,
                      int heading_mdeg, int dt_ms,
                      int *out_action, int *out_target_heading_mdeg);

/* Cache capture-aligned evidence. Only the control tick changes phase or step.
 * Odometers use right-wheel-equivalent encoder counts (lap_odo); positive is forward.
 * Speeds and ranges are mm/s and mm, times are ms, headings and yaw are mdeg and mdeg/s.
 * Each frame is submitted once with its actual capture time and route step ID. */
void route_plan_submit_photo(RoutePlanState *st, const RoutePhotoObservation *obs);
RoutePhotoCommand route_plan_tick_photo(RoutePlanState *st, const RoutePhotoInput *input);

#endif
