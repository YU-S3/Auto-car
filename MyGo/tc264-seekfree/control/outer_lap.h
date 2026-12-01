/**
 * @file outer_lap.h
 * @brief 外圈巡线、拐角逼近、陀螺仪滚动左转与故障保护状态机接口。
 *
 * 数据流上游：vision / vision_features 提取的 RouteView 与板级编码器/IMU/电压；
 * 数据流下游：输出左右轮目标转速 (mrps, 千分之一圈/秒) 与目标偏航角速度 (cdps, 百分之一度/秒)。
 */
#ifndef MYGO_OUTER_LAP_H
#define MYGO_OUTER_LAP_H

#include "camera_geom.h"
#include "vision.h"

/* ==================== 状态机与速度/故障定义 ==================== */
/* 编码器正计数均代表车体前进方向 */
enum Phase { WAIT, STRAIGHT, APPROACH, PIVOT, FINAL_LINE, PARKED, FAULT };

/* 目标轮速常量（单位：mrps，即千分之一轮转/秒；受 MYGO_HIGH_SPEED_MODE 编译开关控制） */
enum {
    STRAIGHT_SPEED = MYGO_DEFAULT_STRAIGHT_MRPS,
    APPROACH_SPEED = MYGO_DEFAULT_APPROACH_MRPS,
    GAP_SPEED = MYGO_DEFAULT_GAP_MRPS,
    MAX_WHEEL_SPEED = MYGO_DEFAULT_MAX_WHEEL_MRPS
};

/* 终端故障码定义（进入 FAULT 后立即切断输出直至复位） */
enum Fault {
    KEY_STOP=1,      /* S3 按键主动停车 */
    VOLTAGE,         /* 电池电压越界（非 7.20V~12.60V） */
    NO_CAMERA,       /* 连续丢帧或相机超时 */
    NO_LINE,         /* 连续丢线或局部线超时 */
    NO_PROGRESS,     /* 轮速堵转/无位移 */
    DISTANCE,        /* 里程或左右轮差越限（例如误转/未出弯） */
    TIME_LIMIT,      /* 单阶段或整圈运行超时 */
    WRONG_WAY,       /* 非转弯阶段出现大幅反转 */
    PAD_FAULT,       /* 接口校验/引脚异常 */
    MOTOR_CLOCK,     /* 驱动时钟或使能标志禁止输出 */
    DRIVE_EXPIRED,   /* 看门狗超时或视觉结果过期 */
    IMU_LOST,        /* 陀螺仪数据过期或静置零偏未就绪 */
    TURN_LIMIT,      /* 转向角度越限（-18° ~ +112°） */
    FAN_SIGNAL,      /* 负压风机反馈信号电平异常 */
    TILT_LIMIT       /* 姿态持续大幅倾仰/翻车翘头保护 */
};

/* 外圈路线控制状态结构体 */
typedef struct RouteControl {
    int phase, fault, age_ms, motion_ms, left0, right0, approach_count;
    int confirmations, misses, no_motion, last_left, last_right, fresh;
    int press_state, press_ms, released_ms, seen_branch, guide_horizon_ms;
    int left_command, right_command;
    int yaw_goal;          /* 目标偏航角速度 (cdps, 左转为正) */
    int heading_mdeg;      /* 累计航向角 (mdeg, 千分之一度) */
    int pivot_start_mdeg;  /* 本次进入 PIVOT 时的起始航向角 (mdeg) */
    int corners;           /* 已完成左直角计数 (0..4) */
    int origin, first_leg, bottom_entry, return_leg, finish_at; /* 矩形四边里程用于末段自动停车 */
    int partial_ms;        /* 仅靠单场局部/预测线维持的累计时间 (ms) */
    int preview_row, preview_ms, preview_odo; /* 直道入弯拐角预检测窗口 */
    int arc_margin;        /* 入弯时根据电压锁存的速度裕量 (mrps) */
    int exit_near, exit_far; /* 上一帧独立捕获的疑似出弯白线坐标 */
    int paired_edges;      /* 双场特征标识：1 轮廓出弯, 2 元件遮挡, 3 双场一致出弯 */
    int guide_heading, guide_distance; /* 最近一次可靠视觉帧对应的航向与里程锚点 */
    short unseen_ms;       /* 连续未见有效引导线时长 (-1 表示当前不可桥接) */
    short trim_cdps;       /* 直道稳态偏心慢积分微调偏航角速度 (cdps) */
    int std_heading_mdeg;  /* 当前直道正交标准航向角 (mdeg, 每完成 1 次左右转按 ±90000 步进) */
    int turn_dir;          /* 当前转向方向：+1=左转，-1=右转（默认 +1） */
    int exit_lock_ms;      /* 出弯后远端寻线与标准航向锁定剩余时长 (ms) */
    int exit_lock_odo;     /* 出弯瞬间编码器里程锚点 */
    int yaw_td_err;        /* 轻量平滑微分滤波状态（抑制高速视觉抖动） */
} RouteControl;

/* 丢线陀螺仪航向保持桥接预算：基于物理距离 280mm / 200mm 换算计数，覆盖最长连续元件区，
 * 时间上限严格小于应用层 VIEW_MAX_AGE_MS (450ms) 以保持看门狗优先级 */
enum {
    BRIDGE_MM = 280,
    CAUTIOUS_BRIDGE_MM = 200,
    BRIDGE_MS = 420,
    CAUTIOUS_MS = 380,
    ARC_MS = 280,
    BRIDGE_COUNTS = (BRIDGE_MM * RIGHT_COUNTS_PER_REV + 36) / 72,
    CAUTIOUS_COUNTS = (CAUTIOUS_BRIDGE_MM * RIGHT_COUNTS_PER_REV + 36) / 72
};

/* 双场上沿拟合历史记录（仅用于跨过大型印刷元件时校验连续性） */
typedef struct {
    unsigned tick;
    int odo, far_x, heading, samples;
    unsigned renewals;
} UpperHistory;

/* ==================== 公开状态机与转向接口 ==================== */

/* 检查丢线期间是否仍处于时间/里程/航向安全预算内（0=允许继续，1~4=不同超限原因） */
int guide_limit(const RouteControl *s, int age, int odo);

/* 在收到可靠视觉帧时更新航向/里程锚点及桥接时间窗 */
void remember_heading(RouteControl *s, RouteView v, int odo);

/* 校验两场独立捕获的上沿拟合结果在里程、位移和航向变化上是否可信 */
int accept_upper_pair(UpperHistory *h, const RouteControl *s, RouteView v, int proof,
                      int entry_odo, int entry_near, int entry_far, int anchor_ms,
                      int odo, int last_view_ms, unsigned tick, unsigned ticks_per_ms, int heading);

/* 判断当前单帧视觉是否满足外圈左直角拐角几何条件 */
int outer_corner(RouteView v);

/* 将左右编码器原始计数转换为以右轮为基准的平均里程 */
int lap_odo(int left, int right);

/* 切换状态机阶段并复位阶段内临时计时与标志 */
void enter_phase(RouteControl *s, int phase, int left, int right);

/* 触发终端故障状态并清零轮速指令 */
void trip(RouteControl *s, int why);

/* PIVOT 阶段高频双向滚动转弯控制（目标绝对正交航向 +/-90°，含 50 ms 前瞻与紧凑内轮速） */
void rolling_turn(RouteControl *s, int yaw_cdps, int dt);

/* PIVOT 阶段高频 IMU 快速出弯检查（转过 82° 且进入正交 +/-10° 或前瞻即将越过 90° 时立即出弯并清零 yaw_goal） */
int pivot_imu_exit_check(RouteControl *s, int yaw_cdps, int left, int right);

/* PIVOT 阶段 5 ms 高频滚动左转控制（兼容包装，转发至 rolling_turn） */
void rolling_left(RouteControl *s, int yaw_cdps, int dt);

/* 从 APPROACH 切入双向 PIVOT 弯道阶段（dir=+1 左转，-1 右转） */
void begin_turn(RouteControl *s, int dir, int left, int right, int cv);

/* 从 APPROACH 正式切入 PIVOT 左转弯道，记录矩形边长并初始化弯内引导锚点 */
void begin_left(RouteControl *s, int left, int right, int cv);

/* 带真实视图年龄 (view_age_ms) 的视觉决策主入口（供实车 app 调用） */
void route_decide_timed(RouteControl *s, RouteView v, int captured, int pressed, int cv,
                        int dt, int left, int right, int torque_applied, int view_age_ms);

/* 兼容离线回放/仿真器的包装入口（自动按 dt 累计视图年龄） */
void route_decide(RouteControl *s, RouteView v, int captured, int pressed, int cv,
                  int dt, int left, int right, int torque_applied);

#endif
