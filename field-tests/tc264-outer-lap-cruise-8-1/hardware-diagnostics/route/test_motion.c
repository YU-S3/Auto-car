/* Execute the production controller against a clock that advances during SPI.
   Includes the first powered update, expiry, stale IMU, and STM rollover. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "vision.h"
#include "control.h"
#define ROUTE_MOTION_HOST
static struct {unsigned frames;RouteView view;RouteControl state;} record;
#define TRACK (&record)
static unsigned sim_time,values[32],addresses[32],used;
static int have_sample=1,cv=830,key=0,fan_stuck=0,gyro_raw=0;
static unsigned *fake_reg(unsigned a){
    static unsigned pad;
    if(a==0xf003c124u){
        unsigned compare=*fake_reg(0xf0108008u);
        pad=!fan_stuck && (sim_time%1000)*3125<compare*1000 ? 4 : 0;
        return &pad;
    }
    if(a==0xf0108010u)a=0xf0108008u; /* model the shadow transfer after a period */
    for(unsigned i=0;i<used;i++)if(addresses[i]==a)return values+i;
    assert(used<32);addresses[used]=a;return values+used++;
}
#define REG(a) (*fake_reg(a))
#define NOW sim_time
#define MS 1000u
#define MOTOR_PORT REG(0xf003b104u)
enum { DIR_L=1<<12,DIR_R=1<<10,ALL_MOTORS=0x1e00 };
static void delay_ticks(unsigned ticks){sim_time+=ticks;}
static int battery_cv(void){return cv;}
static int s3_down(void){return key;}
static void imu_block(unsigned address,unsigned char *out,unsigned count){
    sim_time+=40;
    memset(out,0,count);
    if(address==0x1e)out[0]=have_sample?3:0;
    else{out[4]=gyro_raw&255;out[5]=(gyro_raw>>8)&255;out[10]=0;out[11]=0xc0;}
}
#include "motion.h"
static void fresh_start(unsigned time){
    memset(&record,0,sizeof record);memset(DRIVE,0,sizeof *DRIVE);
    memset(values,0,sizeof values);used=0;fan_stuck=0;sim_time=time;EXPIRED=0;REG(0x7000d088u)=1;have_sample=1;cv=830;key=0;
    record.frames=1;DRIVE->ready=1;DRIVE->period=3125;DRIVE->bias_samples=64;DRIVE->gravity[2]=-1000;
    DRIVE->last=NOW-10*MS;DRIVE->fresh_view=NOW;
    enter_phase(&record.state,STRAIGHT,0,0);record.state.left_command=record.state.right_command=2100;
}
/* Replay both arcs from the previous board log with the same 5 ms controller.
   The log is decimated. Interpolate encoder speed and gyro rate between records;
   use observed voltage at sample times. This estimates commands, not vehicle response. */
static int replay_arcs(const char *path){
    FILE *f=fopen(path,"r");
    if(!f)return 2;
    char line[512];
    if(!fgets(line,sizeof line,f)){fclose(f);return 3;}
    unsigned stamp,last=0;
    int phase,was_arc=0,arc=0,saw_trip=0;
    int speed[2],old_speed[2]={0},yaw,old_yaw=0,volts,old_volts=0,old_ref,old_goal[2],near_x,far_x;
    int remainder[2]={0};
    puts("arc,stm,volts_cv,speed_l_mrps,speed_r_mrps,old_l_mrps,old_r_mrps,replay_l_mrps,replay_r_mrps,old_yaw_cdps,replay_yaw_cdps,fault");
    while(fgets(line,sizeof line,f)){
        if(sscanf(line,"%u,%d,%d,%*d,%*d,%d,%d,%d,%*d,%d,%*d,%*d,%*d,%d,%d,%*d,%*d,%d,%d",
                  &stamp,&speed[0],&speed[1],&old_goal[0],&old_goal[1],&volts,&phase,&near_x,&far_x,&yaw,&old_ref)!=11){
            fclose(f);return 4;
        }
        int terminal=was_arc && phase==FAULT;
        if(phase!=PIVOT && !terminal){was_arc=0;continue;}
        if(!was_arc){
            fresh_start(1000000);arc++;
            RouteControl *s=&record.state;
            s->phase=APPROACH;s->approach_count=1;
            route_decide(s,record.view,1,0,volts,60,2,2,1);
            assert(s->phase==PIVOT);
            DRIVE->fan_duty=FAN_RUN_PERMILLE;DRIVE->fan_ramp_ms=FAN_LEAD_MS;
            REG(FAN_TOM+8)=DRIVE->period*FAN_RUN_PERMILLE/1000;FAN_MUX|=FAN_ALT;
            DRIVE->wheel[0].speed=speed[0];DRIVE->wheel[1].speed=speed[1];
            DRIVE->filtered_yaw=yaw;old_speed[0]=speed[0];old_speed[1]=speed[1];
            old_yaw=yaw;old_volts=volts;last=stamp;
            remainder[0]=remainder[1]=0;
        }
        int span=(stamp-last+25000u)/50000u;
        int slots=span?(span+2)/5:1;
        assert(slots>0 && slots<=20);
        for(int k=1;k<=slots;k++){
            int dt=span?span*k/slots-span*(k-1)/slots:5;
            cv=k==slots?volts:old_volts;
            gyro_raw=-(old_yaw+(yaw-old_yaw)*k/slots)*1000/875;
            for(int i=0;i<2;i++){
                int v=old_speed[i]+(speed[i]-old_speed[i])*k/slots;
                remainder[i]+=v*dt*(i?4209:4002);
                int n=remainder[i]/1000000;remainder[i]%=1000000;
                REG(i?0xf0002e44u:0xf0002e3cu)+=i?n:-n;
            }
            if(k==slots && !old_ref){
                record.state.confirmations=1;record.state.exit_near=near_x;record.state.exit_far=far_x;
            }
            sim_time+=dt*MS;DRIVE->fresh_view=NOW;motion_tick();
            if(!terminal)assert(!record.state.fault && DRIVE->target[0]>0 && DRIVE->target[1]>0);
        }
        printf("%d,%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",arc,stamp,volts,speed[0],speed[1],
               old_goal[0],old_goal[1],DRIVE->target[0],DRIVE->target[1],old_ref,record.state.yaw_goal,record.state.fault);
        if(terminal){
            assert(record.state.fault==VOLTAGE && !DRIVE->pwm_l && !DRIVE->pwm_r && !DRIVE->fan_duty);
            saw_trip=1;
        }
        was_arc=phase==PIVOT;last=stamp;old_volts=volts;old_yaw=yaw;
        old_speed[0]=speed[0];old_speed[1]=speed[1];
    }
    fclose(f);
    return arc==2 && saw_trip?0:5;
}
int main(int argc,char **argv){
    if(argc==2)return replay_arcs(argv[1]);
    /* Same row as the November 27 ground run. Cross the entry distance
       between camera decisions, with the two real CPRs and a live gyro. */
    fresh_start(200000);
    RouteView elbow={1,48,48,63,63,-1,160,45};
    route_decide(&record.state,elbow,1,0,820,70,5000,5200,0);
    route_decide(&record.state,elbow,1,0,820,70,5120,5320,0);
    assert(record.state.phase==APPROACH && record.state.approach_count==4158);
    DRIVE->left_total=record.state.left0+4051;
    DRIVE->right_total=record.state.right0+4263;
    motion_tick();assert(record.state.phase==APPROACH);
    sim_time+=5*MS;
    DRIVE->right_total+=2;
    motion_tick();assert(record.state.phase==PIVOT && record.state.pivot_start_mdeg==0);
    puts("PASS: measured row 63, 6211 -> 4158 counts, pivot on encoder tick before next frame");
    for(int side=-1;side<=1;side+=2){
        fresh_start(200000);
        record.state.heading_mdeg=8000*side;
        record.view=(RouteView){1,STRAIGHT_CENTRE_X,STRAIGHT_CENTRE_X,-1,-1,-1,160,61};
        DRIVE->fan_duty=FAN_RUN_PERMILLE;DRIVE->fan_ramp_ms=FAN_LEAD_MS;
        REG(FAN_TOM+8)=DRIVE->period*FAN_RUN_PERMILLE/1000;FAN_MUX|=FAN_ALT;
        motion_tick();
        assert(side*(DRIVE->target[0]-DRIVE->target[1])>0);
    }
    puts("PASS: inter-frame gyro countersteers accumulated rotation in both directions");
    assert(rolling_floor(2000,0,LEFT_BREAKAWAY)==110);
    assert(rolling_floor(2000,0,RIGHT_BREAKAWAY)==135);
    assert(rolling_floor(2000,2000,RIGHT_BREAKAWAY)==90);
    assert(rolling_floor(2000,3000,RIGHT_BREAKAWAY)==0);
    assert(!rolling_floor(0,0,LEFT_BREAKAWAY) && !rolling_floor(400,0,RIGHT_BREAKAWAY));
    for(int pass=0;pass<5;pass++){
        fresh_start(1000000);
        record.view.valid=1;
        if(pass==1)record.state.phase=FINAL_LINE;
        if(pass==2){
            remember_heading(&record.state,(RouteView){1,48,48,-1,-1,-1,160,61},0);
            record.state.misses=1;
        }
        if(pass==3){
            record.state.phase=PIVOT;record.state.arc_margin=500; /* 8.30 V entry */
            record.state.yaw_goal=2600;record.view.valid=0;
            record.state.left_command=380;record.state.right_command=1128;
        }
        if(pass==4){record.state.approach_count=4000;record.state.phase=APPROACH;record.view.valid=0;}
        /* Same stationary encoders and wheel targets; only phase/line differs. */
        for(int n=0;n<120 && !DRIVE->moving;n++){
            DRIVE->fresh_view=NOW;motion_tick();sim_time+=5*MS;
        }
        assert(DRIVE->moving && !record.state.fault);
        for(int n=0;n<62;n++){DRIVE->fresh_view=NOW;motion_tick();sim_time+=5*MS;}
        if(pass==0){
            assert(DRIVE->pwm_l>=110 && DRIVE->pwm_r>=135);
            for(int n=0;n<1500 && !record.state.fault;n++){
                DRIVE->fresh_view=NOW;motion_tick();sim_time+=5*MS;
            }
            assert(record.state.fault==NO_PROGRESS && !DRIVE->pwm_l && !DRIVE->pwm_r);
        }else if(pass==2)assert(DRIVE->pwm_l<110 && DRIVE->pwm_r<110);
        else if(pass==3)assert(DRIVE->target[0]<500 && DRIVE->pwm_l>0 && DRIVE->pwm_l<110 && DRIVE->pwm_r>=150);
        else assert(DRIVE->pwm_l>=110 && DRIVE->pwm_r>=135);
    }
    puts("PASS: rolling compensation on both corner wheels; missed field and blocked wheels");
    fresh_start(200000);
    for(int n=1;n<=300;n++){
        sim_time=n;
        record.state.phase=n<=180?STRAIGHT:APPROACH;
        trace_motion(810);
    }
    assert(DRIVE->approach_samples==75 && EVENTS[384+10].stm==300 && EVENTS[384+11].stm==48);
    record.state.phase=PIVOT;trace_motion(810);
    assert(DRIVE->approach_samples==75 && EVENTS[384+10].phase==APPROACH);
    puts("PASS: pre-turn rolling history retains chronological samples after wrap and freezes at pivot");
    fresh_start(0xffff0000u);record.state.phase=WAIT;DRIVE->bias_samples=0;
    gyro_raw=1200;
    for(int i=0;i<40;i++){motion_tick();sim_time+=5*MS;}
    assert(!DRIVE->bias_samples);
    gyro_raw=80;
    for(int i=0;i<40;i++){motion_tick();sim_time+=5*MS;}
    assert(DRIVE->bias_samples==32 && magnitude_i(DRIVE->yaw_cdps)<3);
    unsigned ticks=DRIVE->ticks,missed=DRIVE->missed_slots;
    sim_time+=19*MS;motion_tick();motion_tick();
    assert(DRIVE->ticks==ticks+1 && DRIVE->missed_slots>missed);
    gyro_raw=0;
    puts("PASS: stationary-only gyro bias calibration, clock wrap, missed slots do not cause duplicate wheel samples");
    unsigned times[]={1000000u,0xfffffff0u};
    for(unsigned i=0;i<2;i++){
        fresh_start(times[i]);motion_tick();
        assert(record.state.fault==0 && !DRIVE->moving);
        assert(!DRIVE->peak_l && !DRIVE->peak_r && !(PWM_MUX&PWM_ALT));
        assert(!REG(LEFT_TOM+8) && !REG(RIGHT_TOM+8));
        assert(DRIVE->fan_duty==3 && (FAN_MUX&FAN_ALT));
        sim_time+=10*MS;EXPIRED=1;motion_tick();
        assert(record.state.fault==DRIVE_EXPIRED && !DRIVE->moving && !(PWM_MUX&PWM_ALT));
        assert(!DRIVE->fan_duty && !(FAN_MUX&FAN_ALT));
    }
    fresh_start(1000000);have_sample=0;DRIVE->imu_tick=NOW-221*MS;motion_tick();
    assert(record.state.fault==IMU_LOST && !DRIVE->moving && !DRIVE->peak_l);
    fresh_start(200000);
    record.view=(RouteView){1,STRAIGHT_CENTRE_X,STRAIGHT_CENTRE_X,-1,-1,-1,160,61};
    steering(&record.state,record.view);
    unsigned powered=0;
    for(int i=0;i<235;i++){
        REG(0xf0002e3cu)-=DRIVE->target[0]*4002/100000;
        REG(0xf0002e44u)+=DRIVE->target[1]*4209/100000;
        DRIVE->fresh_view=NOW;motion_tick();
        assert(!record.state.fault);
        if(DRIVE->fan_ramp_ms<450)assert(!DRIVE->moving && !DRIVE->target[0] && !DRIVE->target[1]);
        else if(DRIVE->moving)assert(DRIVE->target[0]==DRIVE->target[1] && DRIVE->target[0]<=8000 && DRIVE->fan_checked);
        if(DRIVE->moving){
            assert(DRIVE->pwm_l<200 && DRIVE->pwm_r<200);
            assert(REG(LEFT_TOM+8)==DRIVE->period*DRIVE->pwm_l/1000);
            assert(REG(RIGHT_TOM+8)==DRIVE->period*DRIVE->pwm_r/1000);
            powered++;
        }
        sim_time+=10*MS;
    }
    assert(powered>0 && DRIVE->target[0]==8000 && DRIVE->target[1]==8000);
    puts("PASS: no fixed-duty pulse with simulated wheels tracking the requested speed");
    assert(DRIVE->fan_duty==350 && REG(FAN_TOM+8)==1093);
    puts("PASS: fan ramp alone for 450 ms, full command 35%, active compare 1093/3125");
    record.state.phase=PIVOT;rolling_left(&record.state,0,5);
    DRIVE->fresh_view=NOW;motion_tick();
    assert(DRIVE->target[0]>0 && DRIVE->target[1]>DRIVE->target[0]);
    assert(DRIVE->fan_duty==350);
    sim_time+=10*MS;
    record.state.misses=1;DRIVE->fresh_view=NOW-181*MS;motion_tick();
    assert(!DRIVE->pwm_l && !DRIVE->pwm_r && DRIVE->fan_duty==FAN_RUN_PERMILLE && STM_ICR);
    sim_time+=10*MS;key=1;motion_tick();
    assert(record.state.fault==KEY_STOP && !DRIVE->fan_duty && !(FAN_MUX&FAN_ALT));
    /* The real motion gate and the PI output must both stay live during a
       brief loss. Hold the simulated encoders rolling, with the fan ready. */
    fresh_start(1000000);
    record.view=(RouteView){1,STRAIGHT_CENTRE_X,STRAIGHT_CENTRE_X,-1,-1,-1,160,61};
    record.state.corners=2;
    for(int i=0;i<120;i++){
        DRIVE->fresh_view=NOW; motion_tick(); sim_time+=10*MS;
    }
    route_decide(&record.state,record.view,1,0,830,80,0,0,0);
    DRIVE->fresh_view=NOW;
    record.view.valid=0;
    route_decide(&record.state,record.view,0,0,830,108,0,0,0);
    assert(record.state.misses==1);
    for(int i=0;i<54;i++){
        REG(0xf0002e3cu)-=20;REG(0xf0002e44u)+=21;
        motion_tick();
        assert(DRIVE->pwm_l && DRIVE->pwm_r && DRIVE->target[0] && DRIVE->target[1]);
        sim_time+=5*MS;
    }
    sim_time+=125*MS;motion_tick();
    assert(!DRIVE->pwm_l && !DRIVE->pwm_r);
    puts("PASS 270 ms bounded straight bridge held real PI/TOM commands, then stale cutoff");
    fresh_start(200000);cv=710;motion_tick();
    assert(record.state.fault==VOLTAGE && !DRIVE->fan_duty && !(FAN_MUX&FAN_ALT));
    /* Through the actual motion tick and both TOM compares. Encoders show
       slow forward progress under load and then a sudden release of load. */
    fresh_start(200000);
    for(int i=0;i<6000;i++){
        REG(0xf0002e3cu)-=20;REG(0xf0002e44u)+=21; /* about 0.50 wheel rev/s */
        DRIVE->fresh_view=NOW;motion_tick();
        assert(!record.state.fault && DRIVE->pwm_l<=750 && DRIVE->pwm_r<=750);
        sim_time+=10*MS;
    }
    assert(DRIVE->pwm_l==750 && DRIVE->pwm_r==750);
    assert(REG(LEFT_TOM+8)==2343 && REG(RIGHT_TOM+8)==2343);
    for(int i=0;i<180;i++){
        REG(0xf0002e3cu)-=300;REG(0xf0002e44u)+=316; /* load released */
        DRIVE->fresh_view=NOW;motion_tick();sim_time+=10*MS;
    }
    assert(!record.state.fault && DRIVE->pwm_l<200 && DRIVE->pwm_r<200);
    key=1;motion_tick();assert(record.state.fault==KEY_STOP && !DRIVE->pwm_l && !DRIVE->pwm_r && !DRIVE->fan_duty);
    puts("PASS: moving under target after launch reaches 750/1000, both TOM compares 2343/3125; load release reduces torque and stop cuts all outputs");
    fresh_start(200000);fan_stuck=1;
    for(int i=0;i<60;i++){DRIVE->fresh_view=NOW;motion_tick();sim_time+=10*MS;}
    assert(record.state.fault==FAN_SIGNAL && !DRIVE->fan_duty && !DRIVE->peak_l && !DRIVE->peak_r);
    fresh_start(200000);record.state.phase=PARKED;motion_tick();
    assert(!DRIVE->moving && !DRIVE->fan_duty);
    puts("PASS: forward-only rolling corner, camera expiry, key stop, voltage and fan signal faults");
}
