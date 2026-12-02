/**
 * @file wheel_speed.c
 * @brief 单轮速度估计、起转静摩擦补偿、PWM 斜率限幅 PI 控制及双轮目标转速整形实现。
 */
#include "wheel_speed.h"
#include "control_math.h"

/* ==================== 时间新鲜度与双轮平衡 ==================== */

/* 无符号差值判断时间戳新鲜度，天然兼容 32 位毫秒计数器回卷 */
int sample_is_fresh(unsigned completed,unsigned checked,unsigned limit){
    return checked-completed<=limit;
}

/* 计算左右轮速度跟踪误差差异，返回 [-6, +6]‰ 小幅互补偿以抑制直道跑偏 */
int wheel_balance(const WheelLoop wheel[2], const int goal[2]){
    if(goal[0]<350 || goal[1]<350 || wheel[0].sign!=1 || wheel[1].sign!=1)return 0;
    int difference=(goal[0]-wheel[0].speed)-(goal[1]-wheel[1].speed);
    return bound(difference/300,-6,6);
}

/* ==================== 起转静摩擦补偿与单轮 PI 闭环 ==================== */

/* 根据目标转速与实际转速衰减起转静摩擦补偿：静止起转给足补偿，超速时归零以保证内侧轮可顺畅减速 */
static int rolling_floor(int goal,int actual,int breakaway){
    if(!breakaway || goal<=500)return 0;
    int stopped=breakaway*bound(goal-500,0,300)/300;
    int rolling=stopped*2/3;
    if(actual<=goal)return stopped-(stopped-rolling)*bound(actual,0,goal)/goal;
    return rolling*bound(3*goal-2*actual,0,goal)/goal;
}

void wheel_record_target(WheelLoop *w,int goal,int dt){
    int sign=(goal>0)-(goal<0);
    if(sign!=w->sign || !goal){
        w->integral=w->duty=w->sign_ms=w->stall_ms=w->deficit_ms=0;
        w->sign=sign;
    }
    if(sign) w->sign_ms=bound(w->sign_ms+dt,0,1000);
}

void wheel_observe(WheelLoop *w,int steps,int cpr,int dt){
    int measured=bound(steps,-4000,4000)*1000000/(cpr*dt);
    w->speed+=(measured-w->speed)*dt/(15+dt);
}

/* 前馈 + PI + 抗饱和 + 持续欠速起转补偿 + 正向 PWM 斜率限幅（按 SpeedProfile 适配低/高速） */
static int wheel_effort(WheelLoop *w,int goal,int dt,int trim,int breakaway,
                        const SpeedProfile *prof,int *requested){
    *requested=goal;
    wheel_record_target(w,goal,dt);
    if(!goal)return 0;
    int target=magnitude_i(goal), actual=w->speed*w->sign;
    int error=bound(target-actual,prof->error_clamp_neg,prof->error_clamp_pos);
    int feed_div=prof->feed_div>0?prof->feed_div:115;
    int feed=52+target/feed_div;
    int prop_div=65;
    int proportional=error/prop_div;

    /* 1/4 的起转底噪补偿需由持续欠速 (deficit_ms 0..100ms) 赚取，避免滚动中因单次编码器慢采样误触跳变 */
    int extra=breakaway/4;
    int load=breakaway-extra+extra*bound(w->deficit_ms,0,100)/100;
    int floor=rolling_floor(goal,actual,load);

    int step=error*dt;
    /* 从 15 到 25 圈/秒逐步降低积分增量，避免加速积累的扭矩造成超调。 */
    if(MYGO_HIGH_SPEED_MODE && target>15000){
        int fraction=bound(target-15000,0,10000);
        step-=(int)((long long)step*fraction*30/1000000);
    }
    if(actual>2*target+500 && w->integral>0)step*=4;
    int candidate=bound(w->integral+step,-22*12000,RUN_DUTY_LIMIT*12000);
    int sum=feed+proportional+trim+candidate/12000;
    if(!((sum>RUN_DUTY_LIMIT && step>0) || (sum<floor && step<0)))w->integral=candidate;
    int duty=feed+proportional+trim+w->integral/12000;
    if(actual>2*target+500 && duty>feed)duty=feed;

    /* 限制 PWM 正向增长斜率（高速档允许更快起压，低速档维持 +3‰/ms），同时允许负反馈快速降扭 */
    int max_step_per_ms=prof->cruise_mrps>15000?8:3;
    int rise_limit=w->duty+max_step_per_ms*bound(dt,1,12);
    int release=0;
    w->duty=bound(bound(duty,floor,RUN_DUTY_LIMIT),release,rise_limit);

    w->deficit_ms=actual<target*2/3 ? bound(w->deficit_ms+dt,0,1000) : 0;
    w->stall_ms=(target>=400 && actual<130 && w->duty>=140)?w->stall_ms+dt:0;
    return w->duty;
}

int wheel_effort_observed(WheelLoop *w, int goal, int dt, int trim, int breakaway, int *requested)
{
    SpeedProfile profile = mygo_active_speed_profile();
    return wheel_effort(w, goal, dt, trim, breakaway, &profile, requested);
}

int speed_update_profiled(WheelLoop *w,int goal,int steps,int cpr,int dt,int trim,
                          int breakaway,const SpeedProfile *prof,int *requested){
    SpeedProfile active=prof?*prof:mygo_active_speed_profile();
    wheel_observe(w,steps,cpr,dt);
    return wheel_effort(w,goal,dt,trim,breakaway,&active,requested);
}

int speed_update(WheelLoop *w,int goal,int steps,int cpr,int dt,int trim,int breakaway,int *requested){
    SpeedProfile active=mygo_active_speed_profile();
    return speed_update_profiled(w,goal,steps,cpr,dt,trim,breakaway,&active,requested);
}

/* ==================== 双轮目标速度整形与加减速斜率限制 ==================== */

void shape_wheel_targets_profiled(int goal[2],const int last[2],int dt,int follow,
                                  RouteView v,int yaw,const SpeedProfile *prof,int *settle_ms){
    if(!(goal[0] || goal[1]))return; /* 零目标（停车与传感器过期切断）跳过整形 */
    SpeedProfile active=prof?*prof:mygo_active_speed_profile();
    int offset=magnitude_i(v.near_x-STRAIGHT_CENTRE_X),ahead=magnitude_i(v.far_x-STRAIGHT_CENTRE_X);

    /* 根据直道视觉稳定度维护 settle_ms 稳态恢复窗：非稳态/大偏差/大偏航角速度时限制双轮和速度 */
    if(!follow)*settle_ms=180;
    else if(cruise_stripe(v) && offset<=14 && ahead<=14){
        *settle_ms=0;
    }else if((v.valid!=1 && v.valid!=COMPONENT_STEM && v.valid!=PAIRED_GAP) ||
             v.support<35 || offset>=18 || ahead>=18 || magnitude_i(yaw)>=9000)*settle_ms=300;
    else if(*settle_ms){
        if(offset<=10 && ahead<=10 && v.support>=45 && magnitude_i(yaw)<=4000)
            *settle_ms=bound(*settle_ms-bound(dt,1,12),0,300);
        else *settle_ms=300;
    }

    int pair_limit=(offset>=18 || ahead>=18)?active.pair_limit_narrow:active.pair_limit_wide;
    if(follow && *settle_ms && goal[0]+goal[1]>pair_limit){
        /* 保留差速转向需求的同时压低双轮均速 */
        goal[0]=bound((pair_limit+goal[0]-goal[1])/2,0,pair_limit);
        goal[1]=pair_limit-goal[0];
    }

    /* 对称比例斜率限制：两轮按相同时间跨度推进，支持按当前档位设定 +6/-16 或 +35/-55 rev/s^2 */
    int accel=active.accel_rps2>0?active.accel_rps2:6;
    int decel=active.decel_rps2>0?active.decel_rps2:16;
    int left=goal[0]-last[0],right=goal[1]-last[1];
    int rise=left>right?left:right,fall=left<right?-left:-right;
    int up_ms=(rise+accel-1)/accel,down_ms=(fall+decel-1)/decel;
    int span=up_ms>down_ms?up_ms:down_ms;
    int elapsed=bound(dt,1,12);
    if(span>elapsed){
        goal[0]=last[0]+left*elapsed/span;
        goal[1]=last[1]+right*elapsed/span;
    }
}

void shape_wheel_targets(int goal[2],const int last[2],int dt,int follow,
                         RouteView v,int yaw,int *settle_ms){
    SpeedProfile active=mygo_active_speed_profile();
    shape_wheel_targets_profiled(goal,last,dt,follow,v,yaw,&active,settle_ms);
}
