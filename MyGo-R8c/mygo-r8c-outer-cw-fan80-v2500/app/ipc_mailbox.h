/**
 * @file ipc_mailbox.h
 * @brief TC264D 双核无锁 Ping-Pong 共享邮箱与内存屏障原语。
 *
 * 设计分工：
 *   - CPU0（主控实时核）：独占 2/5 ms 惯导积分、编码器读取、PI 轮速环、状态机决策与硬件看门狗；
 *   - CPU1（视觉计算核）：独占 48 KB 原始 DMA 缓冲、双 11.5 KB 解包帧、视觉算法与双场恢复；
 *   - 核间通信采用双槽无锁 Ping-Pong 邮箱 + dsync 屏障，避免传统锁阻塞与多字段撕裂读。
 */
#ifndef MYGO_IPC_MAILBOX_H
#define MYGO_IPC_MAILBOX_H

#ifndef MYGO_FAST_ROUTE
#define MYGO_FAST_ROUTE 0
#endif
#ifndef MYGO_VISION_PROBE_TEST
#define MYGO_VISION_PROBE_TEST 0
#endif

#include <stdbool.h>
#include <stdint.h>

#include "../control/vision.h"

/* ==================== 双核编译开关与硬件内存屏障 ==================== */

#ifndef MYGO_DUAL_CORE
#ifdef __TASKING__
#define MYGO_DUAL_CORE 1
#else
#define MYGO_DUAL_CORE 0
#endif
#endif

#ifdef __TASKING__
#define MYGO_DSYNC() __dsync()
#else
#define MYGO_DSYNC() __atomic_thread_fence(__ATOMIC_SEQ_CST)
#endif

/* ==================== CPU1 -> CPU0 视觉结果无锁邮箱 ==================== */

typedef struct {
    uint32_t seq;            /* 邮箱发布单调递增序号 */
    uint32_t cam_sequence;   /* 对应板级相机帧序号 */
    uint32_t completed_ms;   /* VSYNC 采图完成时刻 (ms) */
    uint32_t captured_ms;    /* CPU1 视觉处理完成时刻 (ms) */
    int sampled_heading;     /* 与图像采样大致对齐的车体航向角 (mdeg) */
    int odo;                 /* 对应采样里程锚点 */
    int icon;                /* 识别图标类别（调试日志用） */
    int paired_edges;        /* 双场/轮廓特征结果 (0 / OBJECT_GUIDE / MATCHING_FIELDS / 1) */
    ExitStripe exit_stripe;  /* 出弯走廊白线远近支撑观测 */
    int exit_bend;           /* 当前搜索的目标出弯步骤编号 */
    RouteView view;          /* 最终提取并融合后的视觉视图 */
    JunctionView junction;   /* 四方向路口检测结果（供照片路线判断弯口、端口与测距） */
    bool captured;           /* true=成功采集并分析有效相机帧；false=采集超时占位通知 */
    uint32_t observed_ms;    /* 主观测场的时间代理，板端以场起止中点近似 (ms) */
    uint32_t support_ms;     /* 融合使用的最老证据时间 (ms) */
    uint32_t uncertainty_ms; /* 观测时间不确定度 (ms) */
    uint32_t gap_ms;         /* 相邻视觉结果交付间隔 (ms) */
    uint32_t exit_observed_ms, exit_sequence, exit_uncertainty_ms; /* 出弯条纹采图时刻、帧号与时间不确定度 */
    int photo_step;          /* 该帧视觉提取时对应的路线步索引 */
#if MYGO_VISION_PROBE_TEST || MYGO_FAST_ROUTE
    uint32_t run_start_ms;
#endif
} VisionPacket;

typedef struct {
    VisionPacket slot[2];
    volatile uint32_t active_idx;
    volatile uint32_t published_seq;
} VisionMailbox;

/* CPU1 独占写端：先写非活动槽 + 屏障 + 切换槽索引 + 更新发布序号 */
static inline void vision_mailbox_publish(VisionMailbox *m, const VisionPacket *pkt)
{
    uint32_t next = (m->active_idx ^ 1u) & 1u;
    uint32_t seq = m->published_seq + 1u;
    if (seq == 0u) seq = 1u;
    m->slot[next] = *pkt;
    m->slot[next].seq = seq;
    MYGO_DSYNC();
    m->active_idx = next;
    MYGO_DSYNC();
    m->published_seq = seq;
    MYGO_DSYNC();
}

/* CPU0 独占读端：检查新序号并经双次序号校验读取完整快照，无撕裂风险 */
static inline bool vision_mailbox_try_take(const VisionMailbox *m, uint32_t *last_seq, VisionPacket *out)
{
    uint32_t s1 = m->published_seq;
    if (s1 == 0u || s1 == *last_seq) {
        return false;
    }
    for (int attempt = 0; attempt < 3; ++attempt) {
        MYGO_DSYNC();
        uint32_t idx = m->active_idx & 1u;
        MYGO_DSYNC();
        VisionPacket pkt = m->slot[idx];
        MYGO_DSYNC();
        uint32_t s2 = m->published_seq;
        if (s1 == s2 && pkt.seq == s2 && s2 != *last_seq) {
            *out = pkt;
            *last_seq = s2;
            return true;
        }
        s1 = s2;
    }
    return false;
}

/* ==================== CPU0 -> CPU1 控制提示无锁邮箱 ==================== */

typedef struct {
    int phase;               /* 当前状态机阶段 */
    int corners;             /* 已完成转角计数 */
    int age_ms;              /* 当前阶段已运行时长 (ms) */
    int heading_mdeg;        /* 最新惯导积分航向角 (mdeg) */
    int pivot_start_mdeg;    /* 进弯瞬间起始航向角 (mdeg) */
    int odo;                 /* 最新归一化右轮等效里程 */
    int exit_lock_ms;        /* 出弯远端寻线锁定剩余时长 (ms) */
    int guide_distance;      /* 最近可靠引导锚点里程 */
    int guide_heading;       /* 最近可靠引导锚点航向 */
    int unseen_ms;           /* 连续丢线桥接计时 */
    int turn_dir;            /* 当前转弯方向 (+1/-1) */
    uint32_t fresh_view_ms;  /* 最近一次有效视图时刻 */
    uint32_t reset_gen;      /* 单元测试或重启世代计数 */
    bool camera_ready;       /* 相机初始化完成标志 */
    int exit_bend, exit_near_hint, exit_far_hint; /* 预期出弯步号及 y=98/58 像素搜索参考列 */
    int yaw_cdps;            /* 最新陀螺仪竖直轴角速度 (cdps) */
    uint32_t sampled_ms;     /* 控制提示发布时刻 (ms) */
    int photo_step;          /* 当前执行的照片路线步索引 */
#if MYGO_VISION_PROBE_TEST || MYGO_FAST_ROUTE
    uint32_t run_start_ms;
    int distance_mm, speed_mm_s;
    uint8_t fast_phase;
    bool fast_prelook;
#endif
} ControlHint;

typedef struct {
    ControlHint slot[2];
    volatile uint32_t slot_seq[2];
    volatile uint32_t active_idx;
    volatile uint32_t published_seq;
} ControlHintMailbox;

/* CPU0 独占写端：每次 2/5 ms 控制周期更新控制提示快照 */
static inline void control_hint_publish(ControlHintMailbox *m, const ControlHint *hint)
{
    uint32_t next = (m->active_idx ^ 1u) & 1u;
    uint32_t seq = m->published_seq + 1u;
    if (seq == 0u) seq = 1u;
    m->slot[next] = *hint;
    m->slot_seq[next] = seq;
    MYGO_DSYNC();
    m->active_idx = next;
    MYGO_DSYNC();
    m->published_seq = seq;
    MYGO_DSYNC();
}

/* CPU1 只读端：读取最近一致的控制提示 */
static inline bool control_hint_read(const ControlHintMailbox *m, ControlHint *out)
{
    uint32_t s1 = m->published_seq;
    if (s1 == 0u) {
        return false;
    }
    for (int attempt = 0; attempt < 3; ++attempt) {
        MYGO_DSYNC();
        uint32_t idx = m->active_idx & 1u;
        MYGO_DSYNC();
        ControlHint hint = m->slot[idx];
        uint32_t slot_seq = m->slot_seq[idx];
        MYGO_DSYNC();
        uint32_t s2 = m->published_seq;
        if (s1 == s2 && s2 == slot_seq) {
            *out = hint;
            return true;
        }
        s1 = s2;
    }
    return false;
}

#endif
