static void motion_tick(void);
#define SERVICE_WHEELS() motion_tick()
#include "vision.h"
#include "feature_api.h"
#include "icon_log.h"
#include "far_guide.h"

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
    unsigned guide_tick;
    int guide_odo,guide_near,guide_far;
    unsigned edge_fields,gap_fields;
    unsigned gap_tick;
    int gap_odo;
};
_Static_assert(__builtin_offsetof(struct route_runtime,edge_fields)==0xf0,"log decoder offset");
_Static_assert(sizeof(struct route_runtime)<=0x100,"camera history overlaps expiry flag");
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
    int next_field=4;
    int capture=TRACK->sensor?camera_frame(&next_field):-1;
    unsigned sampled=NOW;
    unsigned icon_ticks=0;
    int sampled_heading=s->heading_mdeg;
    int ok=capture==1;
    RouteView v={0,48,48,-1,-1,-1,0,0};
    int pair_result=-1; /* Not attempted, no paired geometry, accepted or rejected. */
    s->paired_edges=0;
    if(ok && FEATURE_API->abi==FEATURE_ABI && FEATURE_API->extension==FEATURE_EXTENSION){
        int icon=0;
        int near_exit=s->corners && s->age_ms<2000 && (s->phase==STRAIGHT || s->phase==FINAL_LINE);
        int late=s->phase==PIVOT && s->heading_mdeg-s->pivot_start_mdeg>=75000;
        int follow=s->phase==STRAIGHT || s->phase==FINAL_LINE;
        int mode=((s->phase==PIVOT || near_exit)?FIND_EXIT:0) | ((late || follow)?FIND_COMPONENT:0);
        s->paired_edges=FEATURE_API->analyse(FRAME,&v,mode,s->phase!=WAIT?&icon:0,motion_tick,&icon_ticks);
        if(s->paired_edges==OBJECT_GUIDE && late && next_field<4 && read_field(next_field,NEXT_FRAME)){
            RouteView other={0};other.threshold=adaptive_cut(NEXT_FRAME);
            if(FEATURE_API->component(NEXT_FRAME,&other,motion_tick) && agree_on_guide(v,other))
                s->paired_edges=MATCHING_FIELDS;
            else {v.valid=0;s->paired_edges=0;}
        }
        int odo=lap_odo((int)enc->total_l,(int)enc->total_r);
        int advance=odo-TRACK->guide_odo;
        if(follow && !s->paired_edges &&
           TRACK->guide_tick && now-TRACK->guide_tick<=650*MS && advance>=0 && advance<=8500){
            RouteView candidate=v;
            int leaving=TRACK->gap_tick && now-TRACK->gap_tick<=320*MS &&
                        odo>=TRACK->gap_odo && odo-TRACK->gap_odo<=4209;
            int proof=FEATURE_API->recover(FRAME,&candidate,TRACK->guide_near,TRACK->guide_far,leaving,motion_tick);
            if(proof && next_field<4 && read_field(next_field,NEXT_FRAME)){
                RouteView other;
                FEATURE_API->analyse(NEXT_FRAME,&other,0,0,motion_tick,0);
                if(FEATURE_API->recover(NEXT_FRAME,&other,TRACK->guide_near,TRACK->guide_far,leaving,motion_tick)==proof &&
                   agree_on_guide(candidate,other)){
                    v=candidate;
                    if(proof==5 || proof==6)v.valid=PAIRED_GAP;
                    if(proof==4)TRACK->edge_fields++;else TRACK->gap_fields++;
                    if(proof==5){TRACK->gap_tick=now;TRACK->gap_odo=odo;}
                }
            }
        }
        if(follow && v.valid!=PAIRED_GAP && (v.valid==2 || !v.valid || v.support<35) && !s->preview_row &&
           !s->paired_edges && v.elbow_y<0 && next_field<4 && read_field(next_field,NEXT_FRAME)){
            RouteView candidate=v;
            int proof=FEATURE_API->pair(FRAME,NEXT_FRAME,&candidate,motion_tick);
            pair_result=proof;
            if(proof>=8 && (!TRACK->guide_tick || !DRIVE->fresh_view ||
               !accept_upper_pair(&DRIVE->upper,s,candidate,proof,TRACK->guide_odo,TRACK->guide_near,
                   TRACK->guide_far,(now-TRACK->guide_tick)/MS,odo,(now-DRIVE->fresh_view)/MS,
                   sampled,MS,sampled_heading))){pair_result=-proof;proof=0;}
            if(proof)v=candidate;
            if(proof==5){v.valid=PAIRED_GAP;TRACK->gap_fields++;TRACK->gap_tick=now;TRACK->gap_odo=odo;}
        }
        if(!follow && s->phase!=WAIT){TRACK->guide_tick=0;TRACK->gap_tick=0;DRIVE->upper.samples=0;}
        else if(v.valid==1 && v.elbow_y<0 && v.support>=35){
            TRACK->guide_tick=now;TRACK->guide_odo=odo;TRACK->guide_near=v.near_x;TRACK->guide_far=v.far_x;
            DRIVE->upper.samples=0;
            TRACK->gap_tick=0;
        }
        /* A symmetric component narrowing into a measured far stripe has a
           centre even when the ordinary narrow-stripe tracker has few rows. */
        if(follow && s->paired_edges==OBJECT_GUIDE && v.side_y<0 && v.support<35)
            v.valid=COMPONENT_STEM;
        TRACK->frames++;
        if(s->phase!=WAIT)observe_icon((IconLog *)0x7000c800u,icon,s->corners,
            lap_odo((int)enc->total_l,(int)enc->total_r),TRACK->frames);
    }else{ok=0;TRACK->bad_frames++;}
    TRACK->view=v;
    unsigned short *timing=(unsigned short *)0x7000c620u+3*((TRACK->calls-1)&31);
    timing[0]=(sampled-now)/(MS/10);
    timing[1]=(NOW-sampled)/(MS/10);
    timing[2]=icon_ticks/(MS/10);
    poll_wheels(enc);
    if(s->phase==WAIT && (DRIVE->bias_samples<12 || !sample_is_fresh(DRIVE->imu_tick,NOW,220*MS)))ok=0;
    if(FEATURE_API->abi!=FEATURE_ABI || FEATURE_API->extension!=FEATURE_EXTENSION){
        trip(s,PAD_FAULT);cut_power();return;
    }
    FEATURE_API->decide(s,v,ok,TRACK->key||s3_down(),battery_cv(),bound(dt,1,10000),
                 (int)enc->total_l,(int)enc->total_r,DRIVE->pwm_l>=140 || DRIVE->pwm_r>=140,
                 (NOW-DRIVE->fresh_view)/MS);
    if(ok && v.valid && !s->misses && (s->phase==STRAIGHT || s->phase==FINAL_LINE))
        s->guide_heading=sampled_heading;
    /* One entry per camera decision. Phase and preview are the result of that decision. */
    struct decision {
        unsigned stm;
        signed char valid, elbow, side, diode, support, preview, phase, misses;
        unsigned char confirmations, corners;
        unsigned short preview_age_ms;
    };
    _Static_assert(sizeof(struct decision)==16,"decision record layout");
    struct decision *history=(struct decision *)0x7000c400u;
    ((signed char *)0x7000c600u)[(TRACK->calls-1)&31]=pair_result;
    history[(TRACK->calls-1)&31]=(struct decision){
        now,ok?v.valid:(capture<0?capture:-5),v.elbow_y,v.side_y,v.diode_y,v.support,s->preview_row,s->phase,s->misses,
        s->confirmations,s->corners,s->preview_row?s->preview_ms:0
    };
    if(ok && (v.valid || s->phase==PIVOT || s->phase==APPROACH))DRIVE->fresh_view=sampled;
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
