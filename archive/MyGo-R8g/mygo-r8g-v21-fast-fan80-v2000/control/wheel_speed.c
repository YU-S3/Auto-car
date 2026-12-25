/**
 * @file wheel_speed.c
 * @brief 编码器轮速估计、目标方向和持续时间记录。
 */
#include "wheel_speed.h"
#include "control_math.h"

/* 无符号差值判断时间戳新鲜度，天然兼容 32 位毫秒计数器回卷 */
int sample_is_fresh(unsigned completed,unsigned checked,unsigned limit){
    return checked-completed<=limit;
}

void wheel_record_target(WheelLoop *w,int goal,int dt){
    int sign=(goal>0)-(goal<0);
    if(sign!=w->sign || !goal){
        w->sign_ms=w->stall_ms=w->rev_ms=0;
        w->tracking_reverse=false;
        w->sign=sign;
    }
    if(sign) w->sign_ms=bound(w->sign_ms+dt,0,1000);
}

void wheel_observe(WheelLoop *w,int steps,int cpr,int dt){
    int measured=(int)((long long)bound(steps,-4000,4000)*1000000/((long long)cpr*dt));
    const int max_delta = bound(dt, 1, 20) * 2000; /* 2000 rev/s^2, in mrps */
    bool reverse = (w->sign > 0 && steps < 0) || (w->sign < 0 && steps > 0);
    bool impossible_spike = magnitude_i(measured) > 55000;
    /* Keep tracking sustained reverse motion so rev_ms can reach 250. */
    if ((reverse || impossible_spike) && !w->tracking_reverse && w->glitch_streak < 15) {
        w->glitch_this_tick = true;
        ++w->glitch_streak;
        return;
    }
    w->tracking_reverse = reverse;
    w->glitch_this_tick = false;
    w->glitch_streak = 0;
    if (!reverse && magnitude_i(measured - w->speed) > max_delta)
        measured = bound(measured, w->speed - max_delta, w->speed + max_delta);
    w->speed+=(measured-w->speed)*dt/((MYGO_HIGH_SPEED_MODE ? 3 : 15)+dt);
}
