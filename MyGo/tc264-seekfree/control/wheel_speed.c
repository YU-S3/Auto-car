#include "wheel_speed.h"
#include "control_math.h"

int sample_is_fresh(unsigned completed,unsigned checked,unsigned limit){
    return checked-completed<=limit;
}

/* Independent PI loops already correct differential error. Keep cross-trim small. */
int wheel_balance(const WheelLoop wheel[2], const int goal[2]){
    if(goal[0]<350 || goal[1]<350 || wheel[0].sign!=1 || wheel[1].sign!=1)return 0;
    int difference=(goal[0]-wheel[0].speed)-(goal[1]-wheel[1].speed);
    return bound(difference/300,-6,6);
}

/* First ground trace with 35% suction: the right wheel consistently needed
   more duty before it rolled. Fade compensation for small steering targets
   and for overspeed, so a slower inside wheel can still slow down. */
static int rolling_floor(int goal,int actual,int breakaway){
    if(!breakaway || goal<=500)return 0;
    int stopped=breakaway*bound(goal-500,0,300)/300;
    int rolling=stopped*2/3;
    if(actual<=goal)return stopped-(stopped-rolling)*bound(actual,0,goal)/goal;
    return rolling*bound(3*goal-2*actual,0,goal)/goal;
}

static int wheel_effort(WheelLoop *w,int goal,int dt,int trim,int breakaway,int *requested){
    int sign=(goal>0)-(goal<0);
    *requested=goal;
    if(sign!=w->sign || !goal){
        w->integral=w->duty=w->sign_ms=w->stall_ms=w->deficit_ms=0;
        w->sign=sign;
    }
    if(!goal)return 0;
    int target=magnitude_i(goal), actual=w->speed*sign;
    int error=bound(target-actual,-10000,6000);
    int feed=52+target/115;
    int proportional=error/145;
    /* A bounded load estimate, retained around the setpoint. Excessive speed
       sheds stored load compensation promptly when a sticking wheel releases. */
    /* Stiction compensation is earned by sustained underspeed. Once
       rolling, do not turn a single slow encoder sample into a kick. */
    int extra=breakaway/4;
    int load=breakaway-extra+extra*bound(w->deficit_ms,0,100)/100;
    int floor=rolling_floor(goal,actual,load);
    int step=error*dt;
    if(actual>2*target+500 && w->integral>0)step*=4;
    int candidate=bound(w->integral+step,-22*12000,RUN_DUTY_LIMIT*12000);
    int sum=feed+proportional+trim+candidate/12000;
    if(!((sum>RUN_DUTY_LIMIT && step>0) || (sum<floor && step<0)))w->integral=candidate;
    int duty=feed+proportional+trim+w->integral/12000;
    if(actual>2*target+500 && duty>feed)duty=feed;
    /* Limit positive torque steps as well as requested speed. Negative feedback
       and all stop paths can still withdraw torque immediately. */
    int rise_limit=w->duty+3*bound(dt,1,12);
    int release=(actual>2*target+500 || target<500)?0:bound(w->duty-dt,0,RUN_DUTY_LIMIT);
    w->duty=bound(bound(duty,floor,RUN_DUTY_LIMIT),release,rise_limit);
    w->sign_ms=bound(w->sign_ms+dt,0,1000);
    w->deficit_ms=actual<target*2/3 ? bound(w->deficit_ms+dt,0,1000) : 0;
    w->stall_ms=(target>=400 && actual<130 && w->duty>=140)?w->stall_ms+dt:0;
    return w->duty;
}

int speed_update(WheelLoop *w,int goal,int steps,int cpr,int dt,int trim,int breakaway,int *requested){
    int measured=bound(steps,-1800,1800)*1000000/(cpr*dt);
    /* Respond before the ~0.12 s left/right speed reversal in the ground log. */
    w->speed+=(measured-w->speed)*dt/(15+dt);
    return wheel_effort(w,goal,dt,trim,breakaway,requested);
}

/* Ordinary drive commands are forward mrps. Advance both setpoints by the
   same fraction of their requested changes, so both start steering in this
   tick even if the inside wheel needs substantially more braking. */
void shape_wheel_targets(int goal[2],const int last[2],int dt,int follow,
                         RouteView v,int yaw,int *settle_ms){
    if(!(goal[0] || goal[1]))return; /* stop and stale-sensor gates bypass shaping */
    int offset=magnitude_i(v.near_x-STRAIGHT_CENTRE_X),ahead=magnitude_i(v.far_x-STRAIGHT_CENTRE_X);
    if(!follow)*settle_ms=180;
    else if(cruise_stripe(v) && offset<=14 && ahead<=14){
        /* Fresh measured through-line. Do not re-latch the 3 rev/s cap on
           every gyro correction. The common slew below still applies. */
        *settle_ms=0;
    }else if(v.valid!=1 || v.support<35 || offset>=18 || ahead>=18 || magnitude_i(yaw)>=9000)*settle_ms=300;
    else if(*settle_ms){
        if(offset<=10 && ahead<=10 && v.support>=45 && magnitude_i(yaw)<=4000)
            *settle_ms=bound(*settle_ms-bound(dt,1,12),0,300);
        else *settle_ms=300;
    }
    int pair_limit=(offset>=18 || ahead>=18)?4200:6000;
    if(follow && *settle_ms && goal[0]+goal[1]>pair_limit){
        /* Preserve the requested wheel difference up to the forward-only
           limit. A far off-centre handoff keeps the mean at 2.1 wheel rev/s. */
        goal[0]=bound((pair_limit+goal[0]-goal[1])/2,0,pair_limit);
        goal[1]=pair_limit-goal[0];
    }
    int left=goal[0]-last[0],right=goal[1]-last[1];
    /* Common time-to-target in ms. Ceiling division keeps each wheel within
       +6/-16 rev/s^2. A late update cannot spend a backlog in one step. */
    int rise=left>right?left:right,fall=left<right?-left:-right;
    int up_ms=(rise+5)/6,down_ms=(fall+15)/16;
    int span=up_ms>down_ms?up_ms:down_ms;
    int elapsed=bound(dt,1,12);
    if(span>elapsed){
        goal[0]=last[0]+left*elapsed/span;
        goal[1]=last[1]+right*elapsed/span;
    }
}
