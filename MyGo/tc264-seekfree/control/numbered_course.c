/* Numbered competition course. Surveyed positions use the rectified floor
 * photograph: one pixel = 4 mm, positive x right, positive y down.
 * The initial pose is the marked start, pointing west. No external position
 * observation is used by this controller. */
#include "numbered_course.h"
#if MYGO_NUMBERED_COURSE
#include <math.h>
#include <stdlib.h>

typedef struct { float x, y; } Point;
typedef struct { Point p; float s; int completed, turning; } Sample;
static const Point vertices[] = {
    {495,37}, {32,32}, {34,502}, {319,502}, {285,254}, {614,250},
    {614,147}, {157,156}, {173,428}, {456,425}, {428,249}, {614,250},
    {618,505}, {787,505}, {785,325}, {921,324}, {911,180}, {1190,177},
    {1178,328}, {981,324}, {992,506}, {1333,505}, {1332,32}, {495,37}
};
enum { VERTICES = sizeof vertices / sizeof vertices[0], BENDS = VERTICES-2, ARC_STEPS = 8 };
static const float circumference = 0.023f * 3.14159265f, track = 0.142f;
static Sample path[2 + (ARC_STEPS+1)*BENDS];
static int samples;
static float bend_entry[BENDS], bend_exit[BENDS];

static float clip(float v,float low,float high) { return fminf(high,fmaxf(low,v)); }
static Point add(Point a,Point b,float k) { return (Point){a.x+k*b.x,a.y+k*b.y}; }
static Point diff(Point a,Point b) { return (Point){a.x-b.x,a.y-b.y}; }
static float dot(Point a,Point b) { return a.x*b.x+a.y*b.y; }
static float length(Point p) { return sqrtf(dot(p,p)); }
static Point unit(Point v) { float d=length(v); return (Point){v.x/d,v.y/d}; }
static Point ground(int i) { return (Point){(vertices[i].x-32)*.004f,(vertices[i].y-32)*.004f}; }
static void append(Point p,int completed,int turning) {
    float s=samples ? path[samples-1].s+length(diff(p,path[samples-1].p)) : 0;
    path[samples++]=(Sample){p,s,completed,turning};
}

static void survey(void) {
    samples=0;
    append(ground(0),0,0);
    for(int i=1;i<=BENDS;++i) {
        Point mid=ground(i), a=unit(diff(mid,ground(i-1))), b=unit(diff(ground(i+1),mid));
        int direction=(a.y*b.x-a.x*b.y)>0 ? 1 : -1;
        Point entry=add(mid,a,-.115f), exit=add(mid,b,.115f);
        append(entry,i-1,direction);
        bend_entry[i-1]=path[samples-1].s;
        for(int j=1;j<=ARC_STEPS;++j) {
            float t=(float)j/ARC_STEPS,u=1-t;
            Point p={u*u*entry.x+2*u*t*mid.x+t*t*exit.x,
                     u*u*entry.y+2*u*t*mid.y+t*t*exit.y};
            append(p,j==ARC_STEPS?i:i-1,j==ARC_STEPS?0:direction);
        }
        bend_exit[i-1]=path[samples-1].s;
    }
    append(ground(VERTICES-1),BENDS,0);
}

/* Advance on adjacent path edges only. This keeps repeated and crossing
 * segments distinct even when their coordinates coincide. */
static float station(CourseFollower *f,Point here) {
    for(;;) {
        Sample a=path[f->edge], b=path[f->edge+1];
        Point v=diff(b.p,a.p);
        float t=dot(diff(here,a.p),v)/dot(v,v);
        if(t<1 || f->edge+2>=samples) return a.s+clip(t,0,1)*(b.s-a.s);
        ++f->edge;
    }
}
static Point ahead(int i,float s) {
    while(i+2<samples && path[i+1].s<s) ++i;
    Sample a=path[i], b=path[i+1];
    return add(a.p,diff(b.p,a.p),clip((s-a.s)/(b.s-a.s),0,1));
}

void course_control(CourseFollower *f,RouteControl *r,RouteView v,
                    const int delta[2],const int wheel_mrps[2],int yaw_cdps,
                    unsigned now,int dt,int fresh_line,int goal[2]) {
    goal[0]=goal[1]=0;
    if(!f->initialized) {
        survey();
        f->x=path[0].p.x; f->y=path[0].p.y;
        f->initialized=1; f->start_ms=f->last_seen_ms=now;
    }
    float ds=.5f*circumference*((float)delta[0]/LEFT_COUNTS_PER_REV+(float)delta[1]/RIGHT_COUNTS_PER_REV);
    float angle=3.14159265f-r->heading_mdeg*(3.14159265f/180000.f);
    float co=cosf(angle),si=sinf(angle);
    f->x+=ds*co; f->y+=ds*si; f->travel+=fabsf(ds);
    Point here={f->x,f->y};
    float s=station(f,here);
    Sample edge=path[f->edge];
    int bend=edge.completed;
    r->corners=bend;
    float remaining=path[samples-1].s-s;
    float to_bend=bend<BENDS ? bend_entry[bend]-s : remaining;
    int phase=edge.turning?PIVOT : bend==BENDS?FINAL_LINE:to_bend<.32f?APPROACH:STRAIGHT;
    if(phase!=r->phase) { r->age_ms=0; r->pivot_start_mdeg=r->heading_mdeg; }
    r->phase=phase; r->age_ms+=dt;
    if(edge.turning) r->turn_dir=edge.turning;
    if(fresh_line) { f->last_seen_ms=now; f->last_seen_travel=f->travel; }
    if(now-f->last_seen_ms>440 || f->travel-f->last_seen_travel>.38f) { trip(r,NO_LINE); return; }
    if(now-f->start_ms>120000) { trip(r,TIME_LIMIT); return; }
    Point on_path=ahead(f->edge,s);
    if(length(diff(here,on_path))>.18f) { trip(r,DISTANCE); return; }

    /* Brake against the upcoming curve, including the controller/motor
     * response distance. Short connecting legs never command full cruise. */
    float actual=(wheel_mrps[0]+wheel_mrps[1])*.0005f*circumference;
    float corner_speed=.46f;
    float brake_dist=fmaxf(0,to_bend-.085f*fmaxf(0,actual));
    float speed=fminf(STRAIGHT_SPEED*.001f*circumference,
                      sqrtf(corner_speed*corner_speed+2*2.8f*brake_dist));
    if(edge.turning) speed=corner_speed;
    if(bend>0 && !edge.turning && s-bend_exit[bend-1]<.10f) speed=fminf(speed,.74f);
    if(bend==BENDS) {
        speed=fminf(speed,sqrtf(2*1.8f*fmaxf(0,remaining-.09f*fmaxf(0,actual))));
        if(remaining<.025f || f->finish_ms) {
            f->finish_ms+=dt;
            r->left_command=r->right_command=0;
            if(fabsf(actual)<.018f && f->finish_ms>=80) r->phase=PARKED;
            return;
        }
        speed=fmaxf(speed,.10f);
    }
    /* Look ahead by actuator latency. Use separate heading and lateral
     * feedback so increasing straight speed doesn't double the steering gain. */
    float lead=clip(.082f*fmaxf(0,actual),.025f,.105f);
    Point a=ahead(f->edge,s+lead), b=ahead(f->edge,s+lead+.035f);
    Point tangent=diff(b,a);
    if(length(tangent)<.001f) tangent=diff(path[samples-1].p,path[samples-2].p);
    tangent=unit(tangent);
    float heading_error=atan2f(si*tangent.x-co*tangent.y,co*tangent.x+si*tangent.y);
    Point error=diff(on_path,here);
    float lateral=tangent.y*error.x-tangent.x*error.y;
    Point pre=diff(ahead(f->edge,s+lead),ahead(f->edge,s+lead-.022f));
    float curve=0;
    if(length(pre)>.002f)
        curve=atan2f(pre.y*tangent.x-pre.x*tangent.y,dot(pre,tangent))/.0285f;
    float omega=4.0f*heading_error+clip(7.f*lateral,-1.4f,1.4f)+speed*curve;
    /* A confident narrow stripe refines the steering on a through leg.
     * The map chooses the exit at a branch, where either stripe may be seen. */
    if(!edge.turning && to_bend>.24f && fresh_line && v.valid==1 && v.support>=38 &&
       abs(v.near_x-45)<14 && abs(v.far_x-45)<18)
        omega+=clip((45-v.near_x)*.028f+(45-v.far_x)*.016f,-.45f,.45f);
    omega=clip(omega,-6.0f,6.0f);
    r->yaw_goal=(int)(omega*5729.58f);
    float feedback=clip(omega-yaw_cdps/5729.58f,-2.0f,2.0f);
    float diff_mps=(omega+feedback)*track*.5f;
    goal[0]=(int)(1000*clip((speed-diff_mps)/circumference,0,MAX_WHEEL_SPEED*.001f));
    goal[1]=(int)(1000*clip((speed+diff_mps)/circumference,0,MAX_WHEEL_SPEED*.001f));
    r->left_command=goal[0]; r->right_command=goal[1];
}
#endif
