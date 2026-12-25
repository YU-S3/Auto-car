/**
 * @file outer_lap.h
 * @brief 照片路线共用的整车阶段枚举、故障码、引导线历史与 S3 发车状态接口。
 *
 * 数据流上游：vision / vision_features 提取的 RouteView 与板级编码器/IMU/电压；
 * 数据流下游：向应用调度层提供阶段切换、航向锚点与故障保护状态。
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

/* 整车共用状态与引导线历史结构体 */
typedef struct RouteControl {
    int phase, fault, age_ms, misses;
    int fresh, press_state, press_ms, released_ms;
    int left_command, right_command;
    int yaw_goal;          /* 目标偏航角速度 (cdps, 左转为正) */
    int heading_mdeg;      /* 累计航向角 (mdeg, 千分之一度) */
    int pivot_start_mdeg;  /* 本次进入 PIVOT 时的起始航向角 (mdeg) */
    int corners;           /* 已完成的路线步骤/弯道索引 */
    int guide_heading, guide_distance, guide_horizon_ms; /* 最近可靠视觉帧对应的航向、里程锚点与桥接时长 */
    short unseen_ms;       /* 连续未见有效引导线时长 (-1 表示当前不可桥接) */
    int std_heading_mdeg;  /* 当前直道正交标准航向角 (mdeg, 每完成 1 次左右转按 ±90000 步进) */
    int turn_dir;          /* 当前转向方向：+1=左转，-1=右转（默认 +1） */
    int exit_lock_ms;      /* 出弯后远端寻线锁定剩余时长 (ms) */
} RouteControl;

/* 丢线陀螺仪航向保持桥接预算：基于物理距离 280mm / 200mm 换算计数，覆盖最长连续元件区，
 * 时间上限严格小于应用层 VIEW_MAX_AGE_MS (450ms) 以保持看门狗优先级 */
enum {
    BRIDGE_MM = 280,
    CAUTIOUS_BRIDGE_MM = 200,
    BRIDGE_MS = 420,
    CAUTIOUS_MS = 380,
    ARC_MS = 280
};

#define BRIDGE_COUNTS mygo_mm_to_counts(BRIDGE_MM)
#define CAUTIOUS_COUNTS mygo_mm_to_counts(CAUTIOUS_BRIDGE_MM)

/* 双场上沿拟合历史记录（仅用于跨过大型印刷元件时校验连续性） */
typedef struct {
    unsigned tick;
    int odo, far_x, heading, samples;
    unsigned renewals;
} UpperHistory;

/* ==================== 公开状态与辅助接口 ==================== */

/* 检查丢线期间是否仍处于时间/里程/航向安全预算内（0=允许继续，1~4=不同超限原因） */
int guide_limit(const RouteControl *s, int age, int odo);

/* 在收到可靠视觉帧时更新航向/里程锚点及桥接时间窗 */
void remember_heading(RouteControl *s, RouteView v, int odo);

/* 校验两场独立捕获的上沿拟合结果在里程、位移和航向变化上是否可信 */
int accept_upper_pair(UpperHistory *h, const RouteControl *s, RouteView v, int proof,
                      int entry_odo, int entry_near, int entry_far, int anchor_ms,
                      int odo, int last_view_ms, unsigned tick, unsigned ticks_per_ms, int heading);

/* 将左右编码器原始计数转换为以右轮为基准的平均里程 */
int lap_odo(int left, int right);

/* 切换运行阶段并复位阶段内计时、失线计数与偏航指令 */
void enter_phase(RouteControl *s, int phase, int left, int right);

/* 触发终端故障状态并清零轮速指令 */
void trip(RouteControl *s, int why);

/* 待机 WAIT 阶段校验连续可用引导线、电池电压与 S3 按压释放起步序列 */
void route_start_key(RouteControl *s, int ready, int pressed, int dt);
void route_start_update(RouteControl *s, RouteView v, int captured, int pressed,
                        int cv, int dt);

#endif
