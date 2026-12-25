/**
 * @file icon_log.h
 * @brief 赛道印刷元件（图标）去重观察日志。
 *
 * 设计约束：将连续多帧重复识别的图标按里程合并为带里程/拐角标签的事件记录，
 * 仅用于调试与赛后诊断，严禁将图标类别或计数反馈到转向或速度控制中。
 */
#ifndef MYGO_ICON_LOG_H
#define MYGO_ICON_LOG_H

/* 图标事件日志结构体（魔数 0x49434f31 = "ICO1"） */
typedef struct {
    unsigned magic, events, counts[8];
    int candidate, streak, locked, clear_frames, last_odo;
    struct { int kind, corner, odo, frame; } recent[24];
} IconLog;

/**
 * @brief 记录单帧图标识别结果并进行连续帧防抖与里程去重。
 * @param log    日志结构体指针
 * @param kind   识别到的图标枚举值（0 表示无图标，7 表示未知图标）
 * @param corner 当前已完成拐角数 (0..4)
 * @param odo    当前归一化里程（右轮计数基准）
 * @param frame  当前累计有效帧序号
 */
static inline void observe_icon(IconLog *log, int kind, int corner, int odo, int frame)
{
    log->magic = 0x49434f31u;
    if (!kind) {
        log->streak = 0;
        if (log->clear_frames < 3) log->clear_frames++;
        /* 连续 3 帧空视野且行进超过 1800 计数后解锁，允许记录下一个元件 */
        if (log->clear_frames >= 3 && odo - log->last_odo > 1800) log->locked = 0;
        return;
    }
    log->clear_frames = 0;
    if (log->candidate != kind) {
        log->candidate = kind;
        log->streak = 0;
    }
    if (log->streak < 4) log->streak++;
    /* 未知图标 (kind==7) 需连续 4 帧确认，已知元件需连续 2 帧确认 */
    if (log->locked || log->streak < (kind == 7 ? 4 : 2)) return;
    unsigned slot = log->events % 24;
    log->recent[slot].kind = kind;
    log->recent[slot].corner = corner;
    log->recent[slot].odo = odo;
    log->recent[slot].frame = frame;
    log->events++;
    log->counts[kind]++;
    log->last_odo = odo;
    log->locked = 1;
}

#endif
