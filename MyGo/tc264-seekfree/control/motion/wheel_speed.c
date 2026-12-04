/**
 * @file wheel_speed.c
 * @brief 编码器轮速估计、目标方向和持续时间记录。
 */
#include "wheel_speed.h"
#include "../common/control_math.h"
#include <stdint.h>

/* 无符号差值判断时间戳新鲜度，天然兼容 32 位毫秒计数器回卷 */
int sample_is_fresh(unsigned completed,unsigned checked,unsigned limit){
    return checked-completed<=limit;
}

void wheel_record_target(WheelLoop *w,int goal,int dt){
    int sign=(goal>0)-(goal<0);
    if(sign!=w->sign || !goal){
        w->sign_ms=w->stall_ms=0;
        w->sign=sign;
    }
    if(sign) w->sign_ms=bound(w->sign_ms+dt,0,1000);
}

void wheel_observe(WheelLoop *w,int steps,int cpr,int dt){
    if(cpr<=0 || dt<=0)return;
    int raw=(int)((int64_t)bound(steps,-4000,4000)*1000000/((int64_t)cpr*dt));
    int max_jump=8000+1500*bound(dt,1,20);
    int diff=raw-w->last_raw;
    if(diff<0)diff=-diff;
    int measured;
    if(w->has_raw && diff>max_jump){
        measured=w->last_raw;
    }else{
        w->last_raw=raw;
        w->has_raw=1;
        measured=raw;
    }
    w->speed+=(measured-w->speed)*dt/(4+dt);
}
