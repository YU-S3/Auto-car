#ifndef MYGO_ICON_LOG_H
#define MYGO_ICON_LOG_H

/* Merge repeated camera sightings into odometry-tagged events, in the same
   spirit as Soberup map_event. Never feed the class or count into steering. */
typedef struct {
    unsigned magic, events, counts[8];
    int candidate, streak, locked, clear_frames, last_odo;
    struct { int kind, corner, odo, frame; } recent[24];
} IconLog;

static inline void observe_icon(IconLog *log, int kind, int corner, int odo, int frame)
{
    log->magic = 0x49434f31u;
    if (!kind) {
        log->streak = 0;
        if (log->clear_frames < 3) log->clear_frames++;
        if (log->clear_frames >= 3 && odo - log->last_odo > 1800) log->locked = 0;
        return;
    }
    log->clear_frames = 0;
    if (log->candidate != kind) {
        log->candidate = kind;
        log->streak = 0;
    }
    if (log->streak < 4) log->streak++;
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
