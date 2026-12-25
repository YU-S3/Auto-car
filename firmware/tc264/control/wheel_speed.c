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
    const int spike_limit = MYGO_DEFAULT_MAX_WHEEL_MRPS > 48000
        ? MYGO_DEFAULT_MAX_WHEEL_MRPS + 8000 : 55000;
    bool impossible_spike = magnitude_i(measured) > spike_limit;
    bool high_speed_emi = !reverse && w->speed >= 45000 && measured - w->speed > 10000;
    bool idle_emi = w->sign == 0 && magnitude_i(w->speed) <= 5000 && magnitude_i(measured) > 10000;
    if (impossible_spike || high_speed_emi || idle_emi) {
        w->glitch_this_tick = true;
        if (w->glitch_streak < UINT8_MAX) ++w->glitch_streak;
        return;
    }
    /* Keep tracking sustained reverse motion so rev_ms can reach 250. */
    if (reverse && !w->tracking_reverse && w->glitch_streak < 15) {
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
