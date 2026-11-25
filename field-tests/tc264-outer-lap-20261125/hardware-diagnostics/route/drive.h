static void motion_tick(void);
#define SERVICE_WHEELS() motion_tick()
#include "vision.h"

#include "control.h"

void *memset(void *dest,int c,unsigned size){
    volatile unsigned char *p=dest;
    for(unsigned i=0;i<size;i++)p[i]=(unsigned char)c;
    return dest;
}

struct route_runtime {
    unsigned magic, calls, frames, last_tick, sensor, key, bursts, bad_frames;
    RouteView view;
    RouteControl state;
};
#define TRACK ((struct route_runtime *)0x7000c000u)
#define MOTOR_PORT REG(0xf003b104u)
enum { PWM_L=1<<11, DIR_L=1<<12, PWM_R=1<<9, DIR_R=1<<10, ALL_MOTORS=0x1e00 };
static int s3_down(void){return !(REG(0xf003c024u)&(1<<7));}
static int battery_cv(void){
    unsigned raw=REG(0xf00207acu);
    if((raw&0x81f00000u)!=0x80b00000u)return 0;
    return ((raw&4095)*3630+2047)/4095;
}
#include "motion.h"
#include "camera.h"
static void route_service(struct enc *enc){
    RouteControl *s=&TRACK->state;
    if(REG(0x7000d09cu)){trip(s,PAD_FAULT);return;}
    motion_tick();
    if(s->phase>=PARKED || NOW-TRACK->last_tick<55*MS)return;
    unsigned now=NOW,dt=(now-TRACK->last_tick)/MS;TRACK->last_tick=now;
    TRACK->calls++;TRACK->key=s3_down();
    if(!TRACK->sensor && (TRACK->calls==1 || TRACK->calls%10==0))
        TRACK->sensor=camera_init();
    int ok=TRACK->sensor && camera_frame();
    RouteView v={0,48,48,-1,-1,-1,0,0};
    if(ok){TRACK->frames++;v=route_view(FRAME);}else TRACK->bad_frames++;
    TRACK->view=v;
    poll_wheels(enc);
    if(s->phase==WAIT && (DRIVE->bias_samples<12 || !sample_is_fresh(DRIVE->imu_tick,NOW,220*MS)))ok=0;
    route_decide(s,v,ok,TRACK->key||s3_down(),battery_cv(),bound(dt,1,10000),
                 (int)enc->total_l,(int)enc->total_r,DRIVE->pwm_l>=140 || DRIVE->pwm_r>=140);
    /* One entry per camera decision. Phase and preview are the result of that decision. */
    struct decision {
        unsigned stm;
        signed char valid, elbow, side, diode, support, preview, phase, misses;
        unsigned char confirmations, corners;
        unsigned short preview_age_ms;
    };
    _Static_assert(sizeof(struct decision)==16,"decision record layout");
    struct decision *history=(struct decision *)0x7000c400u;
    history[(TRACK->calls-1)&31]=(struct decision){
        now,ok?v.valid:-1,v.elbow_y,v.side_y,v.diode_y,v.support,s->preview_row,s->phase,s->misses,
        s->confirmations,s->corners,s->preview_row?s->preview_ms:0
    };
    if(ok && (v.valid || s->phase==PIVOT || s->phase==APPROACH))DRIVE->fresh_view=NOW;
    if(s->phase>=PARKED){cut_power();trace_motion(battery_cv());}
    else if(!s->left_command && !s->right_command)wheel_off();
}
static void draw_route(unsigned page){
    const unsigned char *p=page?packed1:packed0;
    unsigned remaining=0,tag=0;
    for(unsigned col=0;col<30;col++)for(unsigned i=col;i<4050;i+=30){
        if(!remaining){tag=*p++;remaining=tag&127;}
        BUFFER[i]=(tag&128)?0:*p++;
        remaining--;
    }
    unsigned label=TRACK->state.phase;
    if(label==WAIT && TRACK->state.fresh<2)label=7;
    for(int y=0;y<16;y++)for(int x=0;x<6;x++)BUFFER[(y+2)*30+10+x]=route_labels[label][6*y+x];
}
