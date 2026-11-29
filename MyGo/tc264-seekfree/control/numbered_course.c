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
static float wheel_velocity(Reference ref,int side) {
    return ref.speed*(1+(side?1:-1)*half_track*ref.curvature);
}

void course_control(CourseFollower *f,RouteControl *r,RouteView v,
                    const int delta[2],const int wheel_mrps[2],int yaw_cdps,
                    unsigned now,int dt,int fresh_line,int goal[2]) {
    goal[0]=goal[1]=0;
    if(!f->initialized) {
        f->x=.001f*path[0].x_mm; f->y=.001f*path[0].y_mm;
        f->pace=f->pace_limit=1.f;
        f->initialized=1; f->start_ms=f->last_seen_ms=now;
    }
    float ds=.5f*circumference*((float)delta[0]/LEFT_COUNTS_PER_REV+(float)delta[1]/RIGHT_COUNTS_PER_REV);
    float angle=3.14159265f-r->heading_mdeg*(3.14159265f/180000.f);
    float co=cosf(angle),si=sinf(angle);
    f->x+=ds*co; f->y+=ds*si; f->travel+=fabsf(ds);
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
    if(phase!=r->phase) { r->age_ms=0; r->pivot_start_mdeg=r->heading_mdeg; }
    r->phase=phase; r->age_ms+=dt;
    if(edge->turning) r->turn_dir=edge->turning;
    if(fresh_line) { f->last_seen_ms=now; f->last_seen_travel=f->travel; }
    if(now-f->last_seen_ms>440 || f->travel-f->last_seen_travel>.38f) { trip(r,NO_LINE); return; }
    if(now-f->start_ms>120000) { trip(r,TIME_LIMIT); return; }
    Reference here=reference(f->edge,s);
    float dx=here.x-f->x, dy=here.y-f->y;
    if(dx*dx+dy*dy>.18f*.18f) { trip(r,DISTANCE); return; }
    float actual=(wheel_mrps[0]+wheel_mrps[1])*.0005f*circumference;
    /* A sustained discrepancy between encoder-predicted yaw and body gyro
     * is observable when the turn uses more grip than the floor provides.
     * Carry that evidence forward to the subsequent turns of this lap. */
    float wheel_yaw=((float)delta[1]/RIGHT_COUNTS_PER_REV-(float)delta[0]/LEFT_COUNTS_PER_REV)
                   *circumference*1000/(dt*2*half_track);
    f->encoder_yaw+=(wheel_yaw-f->encoder_yaw)*.25f; /* match body gyro filter */
    wheel_yaw=f->encoder_yaw;
    float body_yaw=yaw_cdps/5729.58f;
    if(actual>.55f && fabsf(wheel_yaw)>5.f && wheel_yaw*body_yaw>0 &&
       fabsf(body_yaw)<.80f*fabsf(wheel_yaw)) {
        f->understeer_ms+=dt;
        if(f->understeer_ms>=22) {
            float scale=sqrtf(.88f*fabsf(actual*body_yaw)/(.001f*COURSE_LATERAL_MM_S2));
            f->pace_limit=fminf(f->pace_limit,clip(scale,.58f,1.f));
        }
    } else f->understeer_ms=0;
    f->pace=fmaxf(f->pace_limit,f->pace-.0025f*dt);
    if(path[LAST].station_mm-s<16 || f->finish_ms) {
        f->finish_ms+=dt;
        r->left_command=r->right_command=0;
        if(fabsf(actual)<.018f && f->finish_ms>=80) r->phase=PARKED;
        return;
    }
    float preview=clip(.004f*actual,.001f,.022f);
    float at=fmaxf(s+1000*preview,4);
    Reference ref=reference(f->edge,at);
    Reference next=reference(f->edge,at+15);
    ref.speed*=f->pace;
    next.speed*=f->pace;
    float error=remainderf(angle-ref.heading,2*3.14159265f);
    float lateral=sinf(here.heading)*dx-cosf(here.heading)*dy;
    float steer=9.f*error+clip(22.f*lateral,-1.6f,1.6f);
    if(phase==STRAIGHT && fresh_line && v.valid==1 && v.support>=38 &&
       abs(v.near_x-45)<14 && abs(v.far_x-45)<18)
        steer+=clip((45-v.near_x)*.021f+(45-v.far_x)*.014f,-.34f,.34f);
    float omega=clip(ref.speed*ref.curvature+steer,-24.f,24.f);
    r->yaw_goal=(int)(omega*5729.58f);
    float diff_mps=(omega+clip(.65f*(omega-yaw_cdps/5729.58f),-1.5f,1.5f))*half_track;
    for(int i=0;i<2;++i) {
        float speed=ref.speed+(i?diff_mps:-diff_mps);
        goal[i]=(int)(1000*clip(speed/circumference,0,NUMBERED_WHEEL_LIMIT_MRPS*.001f));
        f->acceleration[i]=clip((wheel_velocity(next,i)-wheel_velocity(ref,i))*
                               fmaxf(actual,.15f)/(.015f*circumference),-420.f,620.f);
    }
    r->left_command=goal[0]; r->right_command=goal[1];
}

/* Static and dynamic feedforward in permille, added to the encoder PI.
 * Nominal wheel gains (rps / unit duty), time constants and dead bands
 * come from this car's calibrated straight/turn fits at 8.3 V. */
int course_wheel_trim(const CourseFollower *f,int side,int pivot,int goal,int cv) {
    const float gain=pivot?(side?146.44f:240.f):(side?212.02f:234.32f);
    const float tau=pivot?(side?.11f:.12f):(side?.21f:.23f);
    float dead=pivot && !side?84.f:51.f;
    float effort=dead+(goal+1000*tau*f->acceleration[side])*830.f/(gain*fmaxf(cv,720));
    return (int)clip(effort,-300,750)-(52+goal/215);
}
#endif
