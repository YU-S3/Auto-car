/* Station-indexed trajectory tracking for the printed competition course.
 * Pose is estimated from wheel increments and gyro; camera trim applies only
 * to reliable through stripes. The plant's true position is never an input. */
#include "numbered_course.h"
#if MYGO_NUMBERED_COURSE
#include <math.h>
#include <stdint.h>
#include <stdlib.h>

typedef struct {
    uint16_t station_mm;
    int16_t x_mm, y_mm, heading_mrad, curvature_mrad_m, speed_mm_s;
    int8_t completed, turning;
} Knot;
#include "numbered_speed.inc"
enum { LAST = sizeof path / sizeof path[0] - 1, BENDS = 22 };
static const float circumference = .023f * 3.14159265f, half_track = .071f;
/* Ground travel per mean wheel revolution, from the 1.70 m push and video fit. */
static const float rolling_per_rev=1.0540771f*.5f*(.0000186383f*4002+.0000186040f*4209);
static float clip(float v,float low,float high) { return fminf(high,fmaxf(low,v)); }

typedef struct { float x, y, heading, curvature, speed; } Reference;
static Reference reference(int i,float mm) {
    while(i<LAST-1 && path[i+1].station_mm<mm) ++i;
    const Knot *a=&path[i], *b=&path[i+1];
    float u=clip((mm-a->station_mm)/(b->station_mm-a->station_mm),0,1);
    return (Reference){
        .001f*(a->x_mm+u*(b->x_mm-a->x_mm)), .001f*(a->y_mm+u*(b->y_mm-a->y_mm)),
        .001f*(a->heading_mrad+u*(b->heading_mrad-a->heading_mrad)),
        .001f*(a->curvature_mrad_m+u*(b->curvature_mrad_m-a->curvature_mrad_m)),
        .001f*(a->speed_mm_s+u*(b->speed_mm_s-a->speed_mm_s))};
}

/* Crossings and the twice-traversed eastbound road have separate stations. */
static float station(CourseFollower *f) {
    for(;;) {
        const Knot *a=&path[f->edge], *b=a+1;
        float dx=b->x_mm-a->x_mm, dy=b->y_mm-a->y_mm;
        float u=((1000*f->x-a->x_mm)*dx+(1000*f->y-a->y_mm)*dy)/(dx*dx+dy*dy);
        if(u<1 || f->edge>=LAST-1)
            return a->station_mm+clip(u,0,1)*(b->station_mm-a->station_mm);
        ++f->edge;
    }
}

void course_control(CourseFollower *f,RouteControl *r,RouteView v,
                    const int delta[2],const int wheel_mrps[2],int yaw_cdps,
                    unsigned now,int dt,int fresh_line,unsigned frame,int powered,int goal[2]) {
    goal[0]=goal[1]=0;
    if(!f->initialized) {
        f->x=.001f*path[0].x_mm; f->y=.001f*path[0].y_mm;
        f->previous_heading=3.14159265f;
        f->initialized=1; f->start_ms=f->last_seen_ms=now;
    }
    /* Manual 1.70 m push and overhead registration, separate left/right rolling distances.
     * Estimate the direction of travel with the measured velocity response. */
    float seconds=.001f*dt;
    float ds=.5f*(delta[0]*.0000186383f+delta[1]*.0000186040f);
    float angle=3.14159265f-r->heading_mdeg*(3.14159265f/180000.f);
    float mid=.5f*(angle+f->previous_heading);
    f->previous_heading=angle;
    float rolling=ds/seconds;
    float tau=.005f+.06443f*clip((fabsf(rolling)-.6f)/2.3f,0,1);
    if(!powered) tau=.015f;
    float decay=expf(-seconds/tau), lag=tau*(1-decay);
    float vx=1.05408f*rolling*cosf(mid), vy=1.05408f*rolling*sinf(mid);
    f->x+=vx*seconds+(f->vx-vx)*lag;
    f->y+=vy*seconds+(f->vy-vy)*lag;
    f->vx=vx+(f->vx-vx)*decay;
    f->vy=vy+(f->vy-vy)*decay;
    f->travel+=fabsf(ds);
    float s=station(f);
    const Knot *edge=&path[f->edge];
    r->corners=edge->completed;
    int phase=edge->turning?PIVOT : edge->completed==BENDS?FINAL_LINE:
              path[f->next_bend].station_mm-s<320?APPROACH:STRAIGHT;
    if(!edge->turning && f->next_bend<=f->edge) {
        f->next_bend=f->edge;
        while(f->next_bend<LAST && !path[f->next_bend].turning) ++f->next_bend;
        if(edge->completed<BENDS) phase=path[f->next_bend].station_mm-s<320?APPROACH:STRAIGHT;
    }
    if(edge->turning) f->bend_end_mm=(int)s;
    if(!edge->turning && edge->completed && s-f->bend_end_mm<170) {
        phase=PIVOT;
        r->corners=edge->completed-1;
    }
    if(phase!=r->phase) { r->age_ms=0; r->pivot_start_mdeg=r->heading_mdeg; }
    r->phase=phase; r->age_ms+=dt;
    if(edge->turning) r->turn_dir=edge->turning;
    if(fresh_line) { f->last_seen_ms=now; f->last_seen_travel=f->travel; }
    if(now-f->last_seen_ms>440 || f->travel-f->last_seen_travel>.38f) { trip(r,NO_LINE); return; }
    if(now-f->start_ms>120000) { trip(r,TIME_LIMIT); return; }
    Reference here=reference(f->edge,s);
    /* Anchor the transverse coordinate once per clean near/far stripe.
     * Use only a straight with a clear sightline; components and crossing arms
     * stay with inertial odometry until a continuous stripe returns. */
    if(frame!=f->used_frame) {
        f->used_frame=frame;
        float relative=remainderf(angle-here.heading,2*3.14159265f);
        if(fresh_line && !edge->turning && phase!=PIVOT && v.valid==1 &&
           v.support>=42 && v.elbow_y<0 && v.side_y<0 && abs(v.near_x-v.far_x)<9 &&
           fabsf(relative)<.16f && path[f->next_bend].station_mm-s>160) {
            float normal_x=-sinf(here.heading), normal_y=cosf(here.heading);
            float near_offset=.0704f*sinf(relative)+.00293f*(v.near_x-45)*cosf(relative);
            float cross=(f->x-here.x)*normal_x+(f->y-here.y)*normal_y;
            float correction=clip(-.20f*(near_offset+cross),-.004f,.004f);
            f->x+=normal_x*correction;
            f->y+=normal_y*correction;
        }
    }
    float dx=here.x-f->x, dy=here.y-f->y;
    if(dx*dx+dy*dy>.18f*.18f) { trip(r,DISTANCE); return; }
    float actual=(wheel_mrps[0]+wheel_mrps[1])*.0005f*circumference;
    f->mean_rps=actual/circumference;
    if(path[LAST].station_mm-s<16 || f->finish_ms) {
        f->finish_ms+=dt;
        r->left_command=r->right_command=0;
        if(fabsf(actual)<.018f && f->finish_ms>=80) r->phase=PARKED;
        return;
    }
    float preview=clip(.010f*actual,.003f,.024f);
    float at=fmaxf(s+1000*preview,4);
    Reference ref=reference(f->edge,at);
    Reference next=reference(f->edge,at+15);
    float ground_speed=hypotf(f->vx,f->vy);
    float lateral=sinf(here.heading)*dx-cosf(here.heading)*dy;
    float yaw_ff=ref.curvature*ground_speed;
    /* The chassis must point inside a rolling bend while its velocity vector lags. */
    float body_lead=atanf(tau*yaw_ff);
    float error=remainderf(angle-ref.heading+body_lead,2*3.14159265f);
    float steer=12.f*error+clip(30.f*lateral,-2.f,2.f);
    if(phase==STRAIGHT && fresh_line && v.valid==1 && v.support>=38 &&
       abs(v.near_x-45)<14 && abs(v.far_x-45)<18)
        steer+=clip((45-v.near_x)*.012f+(45-v.far_x)*.008f,-.18f,.18f);
    float lead_next=atanf(tau*next.curvature*ground_speed);
    float omega=clip(yaw_ff+steer+clip((lead_next-body_lead)*ground_speed/.015f,-5.f,5.f),-18.f,18.f);
    float slope=clip((omega-f->yaw_goal)/seconds,-160.f,160.f);
    f->yaw_slope+=(slope-f->yaw_slope)*seconds/(.012f+seconds);
    f->yaw_goal=omega;
    r->yaw_goal=(int)(omega*5729.58f);
    float diff_mps=(omega+clip(.65f*(omega-yaw_cdps/5729.58f),-1.5f,1.5f))*half_track;
    f->target_rps=ref.speed/rolling_per_rev;
    f->accel_rps2=clip((next.speed-ref.speed)*ground_speed/(.015f*rolling_per_rev),-400.f,500.f);
    f->speed_integral=clip(f->speed_integral+(f->target_rps-f->mean_rps)*seconds,-1.5f,1.5f);
    for(int i=0;i<2;++i) {
        float speed=f->target_rps*circumference+(i?diff_mps:-diff_mps);
        goal[i]=(int)(1000*clip(speed/circumference,.05f,NUMBERED_WHEEL_LIMIT_MRPS*.001f));
    }
    r->left_command=goal[0]; r->right_command=goal[1];
}

/* Track mean encoder speed with feedforward and PI. Allocate differential
 * effort separately from measured yaw, within per-wheel traction limits. */
void course_allocate(const CourseFollower *f,int pivot,int yaw_cdps,int cv,int duty[2]) {
    float wheel_gain=pivot?134.f:124.f;
    float motor_tau=pivot?.050f:.100f;
    float mean=(f->target_rps+motor_tau*f->accel_rps2+.85f*(f->target_rps-f->mean_rps)+3.f*f->speed_integral)
             *830.f/(wheel_gain*fmaxf(cv,720))+(pivot?.023f:0.f);
    mean=clip(mean,0.f,.70f);
    float blend=clip((f->mean_rps-8.f)/32.f,0,1);
    float gain=pivot?79.45f-1.72f*blend:1.f;
    float tau=pivot?.0625f+.1691f*blend:.012f;
    float rate=yaw_cdps/5729.58f;
    float torque=f->yaw_goal+tau*(f->yaw_slope+12.f*(f->yaw_goal-rate));
    float offset=pivot?.16753f:-.19390f;
    float span=2*fminf(mean,.75f-mean);
    if(!pivot) span=fminf(span,.115f);
    float diff=clip(torque*830.f/(gain*fmaxf(cv,720))-offset*mean,-span,span);
    duty[0]=(int)(1000*(mean-.5f*diff)+.5f);
    duty[1]=(int)(1000*(mean+.5f*diff)+.5f);
}
#endif
