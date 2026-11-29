#include "wheel_speed.h"
#ifdef ROUTE_MOTION_HOST
#include "target_shape.h"
#define SHAPE_TARGETS shape_wheel_targets
#else
#define SHAPE_TARGETS FEATURE_API->shape
#endif
#define LEFT_TOM 0xf0108380u
#define RIGHT_TOM 0xf0108300u
#define FAN_TOM 0xf0108000u
#define FAN_MUX REG(0xf003c110u)
#define FAN_ALT (1u<<19)
#define PWM_MUX REG(0xf003b118u)
#define PWM_ALT 0x08000800u
#define EXPIRED REG(0x7000c100u)
#define STM_CMP REG(0xf0000030u)
#define STM_ICR REG(0xf000003cu)
#define STM_ISR REG(0xf0000040u)
enum { FAN_RUN_PERMILLE=350, FAN_LEAD_MS=450 };
struct motion_state {
    unsigned ready, period, ticks, last, fresh_view, pwm_l, pwm_r, imu_seq, imu_tick;
    int yaw_cdps, bias, gravity[3], bias_samples, moving;
    unsigned approach_samples;
    int test_l, test_r;
    int accel[3],gyro[3],left_total,right_total,peak_l,peak_r;
    WheelLoop wheel[2];
    unsigned fan_duty, test_f, trace_count;
    int target[2],balance;
    unsigned fan_checked, deadline, max_gap_ms, missed_slots;
    int bias_sum, quiet_samples;
    unsigned fan_ramp_ms;
    int filtered_yaw;
    int settle_ms;
    unsigned guide_cut;
    UpperHistory upper;
};
_Static_assert(__builtin_offsetof(struct motion_state,upper)==0xf4,"upper history telemetry offset");
_Static_assert(sizeof(struct motion_state)<=0x200,"motion state overlaps camera decisions");
struct motion_event {
    unsigned stm;
    int speed_l,speed_r;
    short duty_l,duty_r,goal_l,goal_r,cv,fan;
    unsigned char phase,fault,misses,support;
    unsigned char near_x,far_x;
    signed char balance;
    unsigned char assist_mask;
    short yaw_cdps,yaw_goal;
};
#ifdef ROUTE_MOTION_HOST
static struct motion_state host_motion;
#define DRIVE (&host_motion)
static struct motion_event EVENTS[448];
#else
#define DRIVE ((struct motion_state *)0x7000c200u)
#define EVENTS ((struct motion_event *)0x70006000u)
#endif
static void wheel_off(void){
    MOTOR_PORT=ALL_MOTORS<<16;PWM_MUX&=~PWM_ALT;
    if(DRIVE->ready){REG(LEFT_TOM+8)=0;REG(RIGHT_TOM+8)=0;}
    DRIVE->moving=0;DRIVE->pwm_l=0;DRIVE->pwm_r=0;
}
static void cut_power(void){
    wheel_off();REG(0xf003c104u)=4u<<16;FAN_MUX&=~FAN_ALT;
    if(DRIVE->ready)REG(FAN_TOM+8)=0;
    DRIVE->target[0]=DRIVE->target[1]=0;
    DRIVE->fan_checked=0;
    DRIVE->fan_ramp_ms=0;DRIVE->fan_duty=0;STM_ICR=0;STM_ISR=1;
}
static void trace_motion(int cv){
    RouteControl *s=&TRACK->state;
    struct motion_event *e=EVENTS+(DRIVE->trace_count++&255);
    e->stm=NOW;e->speed_l=DRIVE->wheel[0].speed;e->speed_r=DRIVE->wheel[1].speed;
    e->duty_l=DRIVE->pwm_l;e->duty_r=DRIVE->pwm_r;e->goal_l=DRIVE->target[0];e->goal_r=DRIVE->target[1];
    e->cv=cv;e->fan=DRIVE->fan_duty;e->phase=s->phase;e->fault=s->fault;
    e->misses=s->misses;e->support=TRACK->view.support;
    e->near_x=TRACK->view.near_x;e->far_x=TRACK->view.far_x;e->balance=DRIVE->balance;
    e->assist_mask=(DRIVE->wheel[0].deficit_ms>=DEFICIT_LOG_MS) | ((DRIVE->wheel[1].deficit_ms>=DEFICIT_LOG_MS)<<1) | (DRIVE->guide_cut<<4);
    e->yaw_cdps=bound(DRIVE->yaw_cdps,-32768,32767);e->yaw_goal=s->yaw_goal;
    if(DRIVE->trace_count<=128)EVENTS[255+DRIVE->trace_count]=*e;
    /* Keep the last ~8 seconds before the pivot, even after a long final leg. */
    if(s->phase<=APPROACH && !(DRIVE->trace_count&3))
        EVENTS[384+(DRIVE->approach_samples++&63)]=*e;
}
static int pwm_setup(void){
    unsigned clock=REG(0xf0036034u),gtm_div=clock>>12&15,stm_div=clock>>8&15;
    if(!gtm_div || (REG(0xf019fd00u)&3) || !stm_div)return 0;
    unsigned period=MS*stm_div/(16*gtm_div);
    if(period<100 || period>65535 || REG(0xf0100304)!=REG(0xf0100308))return 0;
    cut_power();
    REG(0xf0100344)=0;REG(0xf0100300)=2<<22;
    REG(0xf019fd48)&=~0x330u;
    REG(0xf019fd3cu)&=~(3u<<10);
    for(int i=0;i<3;i++){
        unsigned ch=i==0?LEFT_TOM:i==1?RIGHT_TOM:FAN_TOM;
        REG(ch)=0x1800;REG(ch+20)=0;REG(ch+12)=REG(ch+4)=period;
        REG(ch+16)=REG(ch+8)=period/2;
    }
    unsigned enable=(2<<8)|(2<<12);
    REG(0xf0108270)=enable;REG(0xf0108278)=enable;
    REG(0xf0108230)=(enable<<16)|1;
    REG(0xf0108070)=2;REG(0xf0108078)=2;REG(0xf0108030)=(2u<<16)|1;
    delay_ticks(2*MS);
    unsigned start=NOW,n=0,l=0,r=0,f=0;
    while(NOW-start<8*MS){
        l+=REG(LEFT_TOM+24)&1;r+=REG(RIGHT_TOM+24)&1;f+=REG(FAN_TOM+24)&1;n++;
    }
    if(!n)return 0;
    DRIVE->test_l=l*1000/n;DRIVE->test_r=r*1000/n;
    DRIVE->test_f=f*1000/n;
    REG(LEFT_TOM+8)=0;REG(RIGHT_TOM+8)=0;REG(FAN_TOM+8)=0;delay_ticks(2*MS);
    if(DRIVE->test_f<465 || DRIVE->test_f>535)return 0;
    if(DRIVE->test_l<465 || DRIVE->test_l>535 || DRIVE->test_r<465 || DRIVE->test_r>535)return 0;
    REG(0xf0000038)=31;STM_ISR=1;REG(0xf0038490u)=0x401u|(1<<25)|(1<<28);
    EXPIRED=0;STM_CMP=NOW+3*MS;STM_ICR=1;
    __asm__ volatile("enable\n\tisync":::"memory");delay_ticks(6*MS);
    if(!EXPIRED)return 0;
    EXPIRED=0;DRIVE->period=period;DRIVE->ready=1;return 1;
}
static void read_inertial(int active){
    if(!REG(0x7000d088u))return;
    unsigned char raw[12],status;
    imu_block(0x1e,&status,1);
    if(status==255 || (status&3)!=3)return;
    imu_block(0x22,raw,12);
    int quiet=TRACK->state.phase==WAIT && magnitude_i(DRIVE->wheel[0].speed)<70 &&
              magnitude_i(DRIVE->wheel[1].speed)<70;
    int norm=0;
    for(int i=0;i<3;i++){
        int g=(short)(raw[2*i]|raw[2*i+1]<<8),a=(short)(raw[6+2*i]|raw[7+2*i]<<8);
        DRIVE->accel[i]=a*61/1000;DRIVE->gyro[i]=g*875/1000;
        norm+=DRIVE->accel[i]*DRIVE->accel[i];
        if(magnitude_i(DRIVE->gyro[i])>300)quiet=0;
    }
    quiet=quiet && norm>=850*850 && norm<=1150*1150;
    int dot=0;
    for(int i=0;i<3;i++){
        if(quiet)DRIVE->gravity[i]+=(DRIVE->accel[i]-DRIVE->gravity[i])/(DRIVE->quiet_samples+1);
        dot+=DRIVE->gyro[i]*DRIVE->gravity[i];
    }
    int vertical=dot/1000;
    if(quiet){
        DRIVE->bias_sum+=vertical;
        if(++DRIVE->quiet_samples==32){
            DRIVE->bias=DRIVE->bias_sum/32;DRIVE->bias_samples=32;
            DRIVE->bias_sum=DRIVE->quiet_samples=0;
        }
    }else DRIVE->bias_sum=DRIVE->quiet_samples=0;
    DRIVE->yaw_cdps=vertical-DRIVE->bias;
    unsigned sample=NOW, delta=sample-DRIVE->imu_tick;
    if(active && DRIVE->imu_seq && delta<=220*MS)
        TRACK->state.heading_mdeg+=DRIVE->yaw_cdps*(int)((delta+MS/2)/MS)/100;
    DRIVE->imu_seq++;DRIVE->imu_tick=sample;
}
/* Verify the active compare, pin mux and electrical transitions at P9. */
static int fan_signal_ok(void){
    if(!(FAN_MUX&FAN_ALT) || REG(FAN_TOM+16)!=DRIVE->period*FAN_RUN_PERMILLE/1000)return 0;
    if(!DRIVE->fan_checked || NOW-DRIVE->fan_checked>=250*MS){
        unsigned seen=0;
        for(int i=0;i<32 && seen!=3;i++){
            seen|=(REG(0xf003c124u)&4)?2:1;
            delay_ticks(MS/16);
        }
        if(seen!=3)return 0;
        DRIVE->fan_checked=NOW;
    }
    return 1;
}
static void motion_tick(void){
    RouteControl *s=&TRACK->state;
    unsigned now=NOW,elapsed=now-DRIVE->last;
    if(!DRIVE->ready)return;
    unsigned period=WHEEL_PERIOD_MS*MS;
    if(DRIVE->ticks && (int)(now-DRIVE->deadline)<0)return;
    unsigned late=DRIVE->ticks?(now-DRIVE->deadline)/period:0;
    DRIVE->deadline=DRIVE->ticks?DRIVE->deadline+(late+1)*period:now+period;
    int dt=DRIVE->ticks?bound((elapsed+MS/2)/MS,1,1000):WHEEL_PERIOD_MS;
    /* Ignore boot-only blocking panel/camera setup before the first frame. */
    if(TRACK->frames){
        if((unsigned)dt>DRIVE->max_gap_ms)DRIVE->max_gap_ms=dt;
        DRIVE->missed_slots+=late;
    }
    DRIVE->last=now;DRIVE->ticks++;
    int active=s->phase>WAIT && s->phase<PARKED;
    read_inertial(active);
    DRIVE->filtered_yaw+=(DRIVE->yaw_cdps-DRIVE->filtered_yaw)/4;
    unsigned checked=NOW; /* imu_tick is written at the end of the SPI transfer. */
    if(active && (EXPIRED || (DRIVE->moving && !sample_is_fresh(DRIVE->fresh_view,checked,450*MS))))trip(s,DRIVE_EXPIRED);
    if(active && s3_down())trip(s,KEY_STOP);
    if(active && (!sample_is_fresh(DRIVE->imu_tick,checked,220*MS) || DRIVE->bias_samples<12))trip(s,IMU_LOST);
    int cv=battery_cv();if(active && (cv<720 || cv>1260))trip(s,VOLTAGE);
    if(s->phase==APPROACH && !s->misses && s->age_ms<=26000 &&
       sample_is_fresh(DRIVE->fresh_view,checked,180*MS)){
        int dl=DRIVE->left_total-s->left0,dr=DRIVE->right_total-s->right0;
        if((dl+dr)/2>=s->approach_count && magnitude_i(dl-dr)<=4000)
            begin_left(s,DRIVE->left_total,DRIVE->right_total,cv);
    }
    if(s->phase==PIVOT && (!s->misses || (s->left_command || s->right_command)))
        rolling_left(s,DRIVE->filtered_yaw,dt);
    int goal[2]={s->left_command,s->right_command};
    if(goal[0] || goal[1]){
        /* Gyro rate damps wheel slip and transient yaw. Vision supplies the desired rate. */
        int damping=(s->phase==PIVOT && s->heading_mdeg-s->pivot_start_mdeg>50000)?6:2;
        int correction;
        if((s->phase==STRAIGHT || s->phase==FINAL_LINE) && !s->misses){
            /* Subtract yaw already executed since the last usable frame.
               Avoid steering for another full frame on an old lateral error. */
            int rotated=bound(s->heading_mdeg-s->guide_heading,-20000,20000);
            correction=bound((s->yaw_goal-DRIVE->filtered_yaw)/20-rotated/18,-1000,1000);
        }else correction=bound((s->yaw_goal-DRIVE->filtered_yaw)*damping/100,-550,550);
        goal[0]-=correction;goal[1]+=correction;
        goal[0]=bound(goal[0],0,MAX_WHEEL_SPEED);goal[1]=bound(goal[1],0,MAX_WHEEL_SPEED);
    }
    int age=(checked-DRIVE->fresh_view)/MS;
    if(active)DRIVE->guide_cut=0;
    if(active && s->misses){
        int reason=s->phase==APPROACH?(age>180?2:0):
            guide_limit(s,age,lap_odo(DRIVE->left_total,DRIVE->right_total));
        if(reason){goal[0]=goal[1]=0;DRIVE->guide_cut=reason;}
    }
    int fresh_ms=!s->misses && cruise_stripe(TRACK->view) && !s->preview_row &&
        magnitude_i(s->heading_mdeg-s->guide_heading)<=7000?165:125;
    if((s->phase==STRAIGHT || s->phase==FINAL_LINE) && age>fresh_ms){
        int cap=bound(8000-40*bound(age-fresh_ms,0,200),1600,8000);
        if(goal[0]+goal[1]>2*cap){
            goal[0]=bound(cap+(goal[0]-goal[1])/2,1,2*cap-1);
            goal[1]=2*cap-goal[0];
        }
    }
    /* On S3 release the fan ramps alone. Require its full command before
       admitting wheel torque. The fan has no speed or pressure sensor. */
    if(DRIVE->fan_duty<FAN_RUN_PERMILLE)goal[0]=goal[1]=0;
    else if(active && s->phase!=FAULT && !fan_signal_ok())trip(s,FAN_SIGNAL);
    if(!active || s->phase==FAULT)goal[0]=goal[1]=0;
    if(goal[0] || goal[1]){
        RouteView recent=TRACK->view;
        if(!sample_is_fresh(DRIVE->fresh_view,checked,180*MS))recent.valid=0;
        SHAPE_TARGETS(goal,DRIVE->target,dt,s->phase==STRAIGHT || s->phase==FINAL_LINE,
                      recent,DRIVE->filtered_yaw,&DRIVE->settle_ms);
    }
    DRIVE->balance=wheel_balance(DRIVE->wheel,goal);
    int line_load=!s->misses && (TRACK->view.valid || s->phase==APPROACH) && s->phase!=PIVOT;
    int corner_load=s->phase==PIVOT && !s->misses && s->yaw_goal>0;
    unsigned dirs=0;int duty[2];
    for(int i=0;i<2;i++){
        WheelLoop *w=DRIVE->wheel+i;
        unsigned count=REG(i?0xf0002e44u:0xf0002e3cu)&65535u;
        int steps=(short)(count-w->position)*(i?1:-1);w->position=count;
        if(!active || s->phase==FAULT)goal[i]=0;
        if(i)DRIVE->right_total+=steps;else DRIVE->left_total+=steps;
        if(w->sign && goal[i] && ((goal[i]>0)!=(w->sign>0))){
            /* One controller period at zero before a phase-direction reversal. */
            wheel_off();goal[0]=goal[1]=0;duty[0]=0;
        }
        int breakaway=line_load?(i?RIGHT_BREAKAWAY:LEFT_BREAKAWAY):0;
        if(corner_load)breakaway=i?OUTER_BREAKAWAY:90;
        duty[i]=speed_update(w,goal[i],steps,i?4209:4002,dt,i?-DRIVE->balance:DRIVE->balance,breakaway,&DRIVE->target[i]);
        if(w->stall_ms>700)trip(s,NO_PROGRESS);
        if(goal[i] && w->speed*w->sign< -1600 && w->sign_ms>220)trip(s,WRONG_WAY);
        if(goal[i]>0)dirs|=i?DIR_R:DIR_L;
    }
    if(!active || s->phase==FAULT){
        cut_power();if(active)trace_motion(cv);return;
    }
    STM_CMP=NOW+110*MS;STM_ISR=1;STM_ICR=1;
    DRIVE->fan_ramp_ms=bound(DRIVE->fan_ramp_ms+dt,0,FAN_LEAD_MS);
    DRIVE->fan_duty=DRIVE->fan_ramp_ms*FAN_RUN_PERMILLE/FAN_LEAD_MS;
    REG(FAN_TOM+8)=DRIVE->period*DRIVE->fan_duty/1000;
    FAN_MUX|=FAN_ALT;
    if(!duty[0] && !duty[1]){
        wheel_off();if(DRIVE->ticks%6==0)trace_motion(cv);return;
    }
    MOTOR_PORT=dirs|(((DIR_L|DIR_R)&~dirs)<<16);
    REG(LEFT_TOM+8)=DRIVE->period*duty[0]/1000;REG(RIGHT_TOM+8)=DRIVE->period*duty[1]/1000;
    PWM_MUX|=PWM_ALT;
    DRIVE->pwm_l=duty[0];DRIVE->pwm_r=duty[1];DRIVE->moving=1;
    if(duty[0]>DRIVE->peak_l)DRIVE->peak_l=duty[0];
    if(duty[1]>DRIVE->peak_r)DRIVE->peak_r=duty[1];
    if(DRIVE->ticks%6==0)trace_motion(cv);
}
