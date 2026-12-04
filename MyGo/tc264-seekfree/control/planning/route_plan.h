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

#include "../vision/vision.h"

/* ==================== 路线步骤动作与段内元件标志 ==================== */
enum RouteAction {
    ROUTE_STRAIGHT = 0, /* 直穿当前路口或直道通过 */
    ROUTE_LEFT,         /* 左转 90° */
    ROUTE_RIGHT,        /* 右转 90° */
    ROUTE_STOP          /* 到达终点停车 */
};

enum RouteSegFlags {
    SEG_NONE = 0,
    SEG_GAP = 1,          /* 段内存在断口类元件（电容/开关/电池） */
    SEG_WIDE = 2,         /* 段内存在宽实心类元件（二极管/LED/可控硅） */
    SEG_ASYM = 4,         /* 段内存在斜线/非对称元件（三极管/开关斜刀） */
    SEG_NODE_PART = 8,    /* 节点本体由三端元件（可控硅/三极管/MOS）构成 */
    SEG_ALLOW_REENTRY = 16 /* 明确允许该步骤沿合法出弯方向复入已驶直道（如第 10 弯 T 字口） */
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
    unsigned char forbidden_ports; /* 视觉观察到这些端口时拒绝本步骤 */
} RouteStep;

/* ==================== 照片路线阶段、原因、观测与指令结构体 ==================== */
/* 照片路线分段状态机运行在控制周期上，所有角度与角速率均约定左转为正 (mdeg, mdeg/s) */
#include <stdint.h>

/* 照片路线运行阶段枚举 */
enum RoutePhotoPhase {
    PHOTO_STRAIGHT = 0, /* 直道巡线与前方弯口搜索 */
    PHOTO_APPROACH,     /* 已捕获候选弯口，按视距/制动余量逼近入弯点 */
    PHOTO_PIVOT,        /* 弯中枢轴转向与 50 ms 预测收角 */
    PHOTO_RECOVERY,     /* 弯尾出弯恢复与远近双帧出弯条纹验证 */
    PHOTO_TERMINAL,     /* 末段向终点投影距离收敛制动 */
    PHOTO_PARKED,       /* 到达终点并平稳停车 */
    PHOTO_FAULT         /* 触发安全保护并切断输出 */
};

/* 照片路线阶段切换/停机原因枚举 */
enum RoutePhotoReason {
    PHOTO_REASON_NONE = 0,          /* 无异常 */
    PHOTO_REASON_CANDIDATE,         /* 捕获合法候选路口 */
    PHOTO_REASON_CANDIDATE_LOST,    /* 候选路口超时/超距丢失，退回直道 */
    PHOTO_REASON_BRAKING_WINDOW,    /* 来不及在最晚起转点前刹至入弯安全速度 */
    PHOTO_REASON_TURN_ENTER,        /* 满足距离/新鲜度/速度条件，正式进入转弯 */
    PHOTO_REASON_TURN_SETTLED,      /* 陀螺航向与预测角均收敛，切入出弯恢复 */
    PHOTO_REASON_TURN_LIMIT,        /* 弯中耗时、位移或过冲角度超限 */
    PHOTO_REASON_EXIT_CONFIRMED,    /* 双帧确认出弯引导线，推进路线步 */
    PHOTO_REASON_EXIT_LIMIT,        /* 出弯恢复耗时或行程超限 */
    PHOTO_REASON_STOP_REACHED,      /* 到达终点停稳 */
    PHOTO_REASON_STOP_LIMIT,        /* 末段冲过终点容限 */
    PHOTO_REASON_NO_STOP_DISTANCE,  /* 末段缺少停距参数或弯心参考无效 */
    PHOTO_REASON_ROUTE_INVALID,     /* 路线步配置非法或越界 */
    PHOTO_REASON_STRAIGHT_PASSED,   /* 保持航向抵达直穿路口交接位置 */
    PHOTO_REASON_STRAIGHT_LIMIT,    /* 直穿确认或里程推进超限 */
    PHOTO_REASON_STRAIGHT_CONFLICT  /* 直穿锁定后同一位置出现明确拓扑冲突 */
};

/* 单帧对齐后的照片视觉观测（经由 pose_history 按曝光时刻插值对齐） */
typedef struct {
    uint32_t frame_seq, captured_ms, uncertainty_ms; /* 帧序号、中心曝光代理时刻 (ms)、时间不确定度 (ms) */
    int step_idx, capture_odo, capture_heading_mdeg; /* 所属路线步索引、曝光时刻里程及航向 (mdeg) */
    float junction_x_mm, junction_y_mm;              /* 路口在世界坐标系下的估计坐标 (mm) */
    JunctionView junction;                           /* 路口四边端口检测结果 */
    int junction_range_mm, junction_error_mm, junction_strong; /* 路口前向距离 (mm, <=0 无效)、误差 (mm)、强确认标志 */
    int exit_far, exit_near;                         /* 走廊内出弯远端/近端有效性（近端需实测支撑） */
    int exit_heading_mdeg, exit_yaw_ref_mdeg_s;      /* 出弯线绝对方向 (mdeg) 与相对纠偏角速率 (mdeg/s) */
} RoutePhotoObservation;

/* 每个控制周期喂给照片路线状态机的输入快照 */
typedef struct {
    uint32_t now_ms;                                 /* 当前系统毫秒时刻 */
    int odo, heading_mdeg, yaw_mdeg_s, yaw_valid;    /* 当前归一化里程、航向 (mdeg)、角速率 (mdeg/s) 及有效标志 */
    int speed_mm_s, cruise_mm_s, observe_limit_mm_s; /* 实测地速、巡航目标、观测/视距限速上限 (mm/s) */
    int line_yaw_ref_mdeg_s;                         /* 直道巡线输出的偏航参考角速率 (mdeg/s) */
    int exit_progress_valid, exit_progress_mm;       /* 沿出弯方向相对弯心的实测前向投影进度有效标志及距离 (mm) */
    int line_valid;                                  /* 当前直道循线观测有效且新鲜 */
    int fan_permille;                                /* 当前激活负压占空比 (‰，<=0 使用 MYGO_FAN_PERMILLE) */
} RoutePhotoInput;

/* 照片路线每个控制周期输出的速度与偏航控制指令 */
typedef struct {
    enum RoutePhotoPhase phase;
    enum RoutePhotoReason reason;
    int mean_mm_s, yaw_ref_mdeg_s, exit_heading_mdeg, exit_confirmations;
    int remaining_turn_mm, drs_eligible;
} RoutePhotoCommand;

enum { MYGO_ROUTE_MAX_STEPS = 32 };

/* 首圈自学习/先验段距剖面 */
typedef struct {
    int count;
    int dist_mm[MYGO_ROUTE_MAX_STEPS];
    uint8_t valid[MYGO_ROUTE_MAX_STEPS];
    int from_corner_centres; /* Distances are surveyed between corner centres. */
} RoutePriorProfile;

/* 照片路线内部运行时状态（仅在控制周期内更新） */
typedef struct {
    enum RoutePhotoPhase phase;
    enum RoutePhotoReason reason;
    uint32_t phase_start_ms, corner_frame_seq;
    float corner_x_mm, corner_y_mm;
    struct { float x0, y0, x1, y1; } driven_legs[24];
    unsigned leg_count;
    int have_leg_start;
    float leg_start_x, leg_start_y;
    int phase_start_odo, corner_odo, exit_heading_mdeg;
    int origin_heading_mdeg, reference_heading_mdeg, pivot_start_heading_mdeg, direction;
    int pending, have_frame;
    RoutePhotoObservation observation;
    uint32_t last_frame_seq, last_capture_ms, last_uncertainty_ms;
    int corner_frames, corner_strong, corner_error_mm, corner_capture_odo;
    int corner_obscured; /* 同一候选当前证据不足，等待重新双帧确认 */
    uint32_t corner_capture_ms, corner_uncertainty_ms;
    int alt_corner_odo, alt_corner_frames;
    uint32_t alt_corner_ms;
    int exit_have_history, exit_confirmations, exit_near;
    int exit_observed_heading_mdeg, exit_yaw_ref_mdeg_s;
    int exit_capture_odo;
    uint32_t exit_capture_ms, exit_uncertainty_ms;
    int completed_turns;       /* 已完成并接回出口线的转弯数 */
    int straight_locked;    /* 已锁定直穿路口的位置，继续按里程推进 */
    int passed_straight;      /* 上一步为直穿路口 */
    int passed_straight_odo, passed_straight_error_mm; /* 上一直穿路口的中心计数和定位误差 */
    RoutePhotoObservation preview[2]; /* 出弯恢复阶段预观测的下一节点双曝光 */
    unsigned preview_count;
    int next_brake;
    uint32_t next_brake_ms;
    int prior_anchored, reloc_count;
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
    RoutePriorProfile prior;
    RoutePriorProfile learned;
} RoutePlanState;

/* 默认 4 弯外圈标准路线表（不绑定特定场地长度） */
extern const RouteStep MYGO_OUTER_LAP_PLAN[5];

/* 24 路标赛道纯视觉+正交航向通用表（根据赛场照片转向序列生成，不依赖实拍像素底图坐标） */
enum { MYGO_NUMBERED_PHOTO_STEP_COUNT = 24 };
extern const RouteStep MYGO_NUMBERED_PHOTO_PLAN[MYGO_NUMBERED_PHOTO_STEP_COUNT];

/* ==================== 路线引擎控制接口 ==================== */

/* 初始化路线规划器状态，记录起点编码器里程与初始航向 */
void route_plan_init(RoutePlanState *st, const RouteStep *steps, int count,
                     int start_odo, int start_heading_mdeg);

/* 载入首圈学习或标定先验段距剖面 */
void route_plan_load_prior(RoutePlanState *st, const RoutePriorProfile *prior);

/* 查询当前步骤有效段距 (mm)：优先先验剖面，否则回退静态步骤配置 */
int route_plan_effective_dist_mm(const RoutePlanState *st, int step_idx);

/* 沿连续直穿路段向后累积，计算到达下一个需减速节点（转弯或停车）的剩余先验距离 (mm)，不足先验返回 -1 */
int route_plan_remaining_to_next_brake_mm(const RoutePlanState *st, int odo, int *out_endpoint_is_stop);

/* 判断当前里程是否处于当前步骤允许触发视觉转弯的窗口内 */
int route_plan_in_window(const RoutePlanState *st, int odo);

/* 获取当前步骤配置指针（越界或未初始化返回 NULL） */
const RouteStep *route_plan_current(const RoutePlanState *st);

/* 每帧调用：结合路口检测结果、当前里程和航向推进路线步骤。
 * 返回值：1=发生阶段跃迁（如触发转弯、转弯完成进入下一段、或到达终点）；0=保持不变。 */
int route_plan_update(RoutePlanState *st, const JunctionView *jv, int odo,
                      int heading_mdeg, int dt_ms,
                      int *out_action, int *out_target_heading_mdeg);

/* 检查候选距离误差与必要/禁止端口，供视觉侧筛选候选；时序和位姿由控制周期验证。 */
int route_plan_photo_junction_matches(const RouteStep *step, const RoutePhotoObservation *obs);

/* 候选优先级：0 忽略，1 新匹配，2 同址争议，3 同址匹配。
 * 同为 2 时优先选择 route_plan_photo_junction_matches() 返回真者。 */
int route_plan_photo_candidate_priority(const RoutePlanState *st, const RoutePhotoObservation *obs);

/* 缓存与拍摄时刻对齐的视觉观测；仅由控制周期 tick 推进阶段与步骤。
 * 里程使用右轮等效编码器计数 (lap_odo)，前进为正；速度/距离单位 mm/s、mm，时间单位 ms，
 * 航向与偏航角速率单位分别为 mdeg 与 mdeg/s。每帧随真实捕获时间与路线步编号提交一次。 */
void route_plan_submit_photo(RoutePlanState *st, const RoutePhotoObservation *obs);

/* 控制周期核心执行函数：融合缓存视觉观测与惯导/里程推算当前照片路线目标指令 */
RoutePhotoCommand route_plan_tick_photo(RoutePlanState *st, const RoutePhotoInput *input);

#endif
