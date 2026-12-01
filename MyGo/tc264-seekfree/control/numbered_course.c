/* Station-indexed trajectory tracking for the printed competition course.
 * Pose is estimated from wheel increments and gyro; camera trim applies only
 * to reliable through stripes. The plant's true position is never an input. */
#include "numbered_course.h"
#include <math.h>
#include <stdint.h>
#include <stdlib.h>

#include "course_dynamics.h"

typedef struct {
    uint16_t station_mm;
    int16_t x_mm, y_mm, heading_mrad, curvature_mrad_m, speed_mm_s;
    int8_t completed, turning;
} Knot;
#include "numbered_speed.inc"
enum { LAST = sizeof path / sizeof path[0] - 1, BENDS = 22 };
static const float circumference = COURSE_WHEEL_DIAMETER_M * 3.14159265f;
static const float half_track = COURSE_HALF_TRACK_M;
/* 单圈等效地面行进距离（基于 1.70 m 手推与顶拍标定） */
static const float rolling_per_rev =
    COURSE_ROLLING_TRAVEL_SCALE * .5f * (COURSE_LEFT_M_PER_COUNT * LEFT_COUNTS_PER_REV +
                                         COURSE_RIGHT_M_PER_COUNT * RIGHT_COUNTS_PER_REV);
static float clip(float v,float low,float high) { return fminf(high,fmaxf(low,v)); }
static float scaled_speed(float raw_speed) {
    if (MYGO_SPEED_SCALE_PERMILLE == 1000) return raw_speed;
    float s = raw_speed * (MYGO_SPEED_SCALE_PERMILLE * .001f);
    return raw_speed > .08f ? fmaxf(.08f, s) : raw_speed;
}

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

/* 仅在当前直道段因纵向重定位回退时允许站号向后调整，绝不跨过前序弯道 */
static float relocalize_station(CourseFollower *f) {
    while(f->edge>0 && !path[f->edge-1].turning) {
        const Knot *a=&path[f->edge], *b=a+1;
        float dx=b->x_mm-a->x_mm, dy=b->y_mm-a->y_mm;
        float u=((1000*f->x-a->x_mm)*dx+(1000*f->y-a->y_mm)*dy)/(dx*dx+dy*dy);
        if(u>=0) break;
        --f->edge;
    }
    return station(f);
}

static int corner_range_mm(int elbow_y) {
    static const int range_mm[]={550,428,342,278,228,189,156,129,107,87,70,56,44};
    int row=elbow_y<0?0:elbow_y>119?119:elbow_y;
    int bin=row/10;
    return range_mm[bin]+(range_mm[bin+1]-range_mm[bin])*(row%10)/(bin==11?9:10);
}

void course_control(CourseFollower *f,RouteControl *r,RouteView v,
                    const int delta[2],const int wheel_mrps[2],int yaw_cdps,
                    unsigned now,int dt,int fresh_line,unsigned frame,int powered,int goal[2]) {
    goal[0]=goal[1]=0;
    if(!f->initialized) {
        f->x=.001f*path[0].x_mm; f->y=.001f*path[0].y_mm;
        f->previous_heading=3.14159265f;
        f->initialized=1; f->relocalized_bend=-1; f->start_ms=f->last_seen_ms=now;
    }
    /* Manual 1.70 m push and overhead registration, separate left/right rolling distances.
     * Estimate the direction of travel with the measured velocity response. */
    float seconds=.001f*dt;
    float ds=.5f*(delta[0]*COURSE_LEFT_M_PER_COUNT+delta[1]*COURSE_RIGHT_M_PER_COUNT);
    float angle=3.14159265f-r->heading_mdeg*(3.14159265f/180000.f);
    float mid=.5f*(angle+f->previous_heading);
    f->previous_heading=angle;
    float rolling=ds/seconds;
    float tau=COURSE_VEL_TAU_BASE_S+COURSE_VEL_TAU_SPAN_S*clip((fabsf(rolling)-.6f)/2.3f,0,1);
    if(!powered) tau=COURSE_VEL_TAU_UNPOWERED_S;
    float decay=expf(-seconds/tau), lag=tau*(1-decay);
    float vx=COURSE_ROLLING_TRAVEL_SCALE*rolling*cosf(mid), vy=COURSE_ROLLING_TRAVEL_SCALE*rolling*sinf(mid);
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
        /* 阶段 3.1：直道末段检测到可靠拐角时，按针孔地面投影距对纵向弧长 s 做每弯一次的有界重定位 */
        if(fresh_line && !edge->turning && phase!=PIVOT && f->next_bend>f->edge && f->next_bend<LAST &&
           f->relocalized_bend!=edge->completed && v.valid==1 &&
           v.elbow_y>=24 && v.elbow_y<=92 && v.diode_y<0 && fabsf(relative)<.18f) {
            int bend_end=f->next_bend;
            while(bend_end<LAST && path[bend_end].turning) ++bend_end;
            float apex_s=path[f->next_bend].station_mm+
                         .61f*(path[bend_end].station_mm-path[f->next_bend].station_mm);
            float err_mm=(apex_s-s)-(float)corner_range_mm(v.elbow_y);
            if(fabsf(err_mm)<=COURSE_RELOC_GATE_MM) {
                float corr_mm=clip(.5f*err_mm,-COURSE_RELOC_MAX_MM,COURSE_RELOC_MAX_MM);
                f->x+=cosf(here.heading)*.001f*corr_mm;
                f->y+=sinf(here.heading)*.001f*corr_mm;
                s=relocalize_station(f);
                edge=&path[f->edge];
                here=reference(f->edge,s);
                f->relocalized_bend=edge->completed;
                f->reloc_count++;
                f->last_reloc_mm=(int)(corr_mm+(corr_mm>=0?.5f:-.5f));
            }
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
#if MYGO_ENABLE_YAW_ESO
    {
        float meas_rate=yaw_cdps/5729.58f;
        float err_eso=meas_rate-f->eso_rate;
        float b1=2.f*COURSE_YAW_ESO_BW, b2=COURSE_YAW_ESO_BW*COURSE_YAW_ESO_BW;
        float accel_cmd=(omega-meas_rate)/fmaxf(edge->turning?COURSE_YAW_TAU_PIVOT_BASE_S:COURSE_YAW_TAU_STRAIGHT_S,.012f);
        f->eso_rate+=seconds*(f->eso_dist+accel_cmd+b1*err_eso);
        f->eso_dist=clip(f->eso_dist+seconds*(b2*err_eso),-COURSE_YAW_ESO_CLAMP,COURSE_YAW_ESO_CLAMP);
    }
#endif
    float diff_mps=(omega+clip(.65f*(omega-yaw_cdps/5729.58f),-1.5f,1.5f))*half_track;
    float target_speed=scaled_speed(ref.speed);
    float next_speed=scaled_speed(next.speed);
    f->target_rps=target_speed/rolling_per_rev;
    f->accel_rps2=clip((next_speed-target_speed)*ground_speed/(.015f*rolling_per_rev),-400.f,500.f);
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
    float wheel_gain=pivot?COURSE_MEAN_GAIN_PIVOT:COURSE_MEAN_GAIN_STRAIGHT;
    float motor_tau=pivot?COURSE_MOTOR_TAU_PIVOT_S:COURSE_MOTOR_TAU_STRAIGHT_S;
    float mean=(f->target_rps+motor_tau*f->accel_rps2+.85f*(f->target_rps-f->mean_rps)+3.f*f->speed_integral)
             *COURSE_NOMINAL_VOLTAGE_CV/(wheel_gain*fmaxf(cv,COURSE_MIN_VOLTAGE_COMP_CV))
             +(pivot?COURSE_PIVOT_FEED_OFFSET:0.f);
    mean=clip(mean,0.f,COURSE_MAX_MEAN_DUTY);
    float blend=clip((f->mean_rps-8.f)/32.f,0,1);
    float gain=pivot?COURSE_YAW_GAIN_PIVOT_BASE-COURSE_YAW_GAIN_PIVOT_SLOPE*blend:COURSE_YAW_GAIN_STRAIGHT;
    float tau=pivot?COURSE_YAW_TAU_PIVOT_BASE_S+COURSE_YAW_TAU_PIVOT_SLOPE_S*blend:COURSE_YAW_TAU_STRAIGHT_S;
    float rate=yaw_cdps/5729.58f;
    float torque=f->yaw_goal+tau*(f->yaw_slope+12.f*(f->yaw_goal-rate));
#if MYGO_ENABLE_YAW_ESO
    torque-=tau*f->eso_dist;
#endif
    float offset=pivot?COURSE_OFFSET_PIVOT:COURSE_OFFSET_STRAIGHT;
    float span=2*fminf(mean,COURSE_MAX_WHEEL_DUTY-mean);
    if(!pivot) span=fminf(span,COURSE_STRAIGHT_DIFF_SPAN);
    float diff=clip(torque*COURSE_NOMINAL_VOLTAGE_CV/(gain*fmaxf(cv,COURSE_MIN_VOLTAGE_COMP_CV))-offset*mean,-span,span);
    duty[0]=(int)(1000*(mean-.5f*diff)+.5f);
    duty[1]=(int)(1000*(mean+.5f*diff)+.5f);
}

int course_drs_eligible(const CourseFollower *f,const RouteControl *r) {
#if MYGO_ENABLE_DRS
    if(!f || !r || !f->initialized || r->phase!=STRAIGHT || f->next_bend<=f->edge || f->next_bend>=LAST)
        return 0;
    int s=path[f->edge].station_mm;
    int to_bend=path[f->next_bend].station_mm-s;
    int since_exit=path[f->edge].completed?(s-f->bend_end_mm):COURSE_DRS_EXIT_MM+1;
    return to_bend>COURSE_DRS_LEAD_MM && since_exit>COURSE_DRS_EXIT_MM;
#else
    (void)f;
    (void)r;
    return 0;
#endif
}
