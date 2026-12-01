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
static float mix(float a, float b, float u) { return a + u * (b - a); }
static float wrap_angle(float angle) { return remainderf(angle, 2.f * 3.14159265f); }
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

static int upcoming_bend(CourseFollower *f) {
    if (f->next_bend <= f->edge) {
        f->next_bend = f->edge;
        while (f->next_bend < LAST && !path[f->next_bend].turning) ++f->next_bend;
    }
    return f->next_bend;
}

static void begin_bend(CourseFollower *f, RouteControl *r) {
    const Knot *edge = &path[f->edge];
    if (!edge->turning || f->bend_id == edge->completed + 1) return;
    f->bend_id = edge->completed + 1;
    f->bend_entry = f->bend_exit = f->edge;
    while (f->bend_entry > 0 && path[f->bend_entry - 1].turning &&
           path[f->bend_entry - 1].completed == edge->completed) --f->bend_entry;
    while (f->bend_exit < LAST && path[f->bend_exit].turning) ++f->bend_exit;
    r->age_ms = 0;
    r->pivot_start_mdeg = r->heading_mdeg;
    r->turn_dir = edge->turning;
    f->exit_frames = 0;
    f->exit_good_bend = 0;
    f->exit_near_measured = 0;
    f->exit_visual_weight = 0.f;
    f->exit_released = f->exit_speed_stage = 0;
}

/* Table headings turn in the opposite sense to the gyro. Keep the yaw
 * request in gyro convention, with seconds and radians throughout. */
static float settle_yaw(CourseFollower *f, float station_mm, float heading, float rate,
                        float omega, float seconds) {
    const Knot *edge = &path[f->edge];
    float mix_target = edge->turning ? 1.f : 0.f;
    if (!edge->turning && f->next_bend < LAST) {
        float distance = path[f->next_bend].station_mm - station_mm;
        mix_target = clip(1.f - distance / 60.f, 0.f, 1.f);
    }
    if (f->bend_id) {
        const Knot *exit = &path[f->bend_exit];
        f->exit_heading_error = wrap_angle(heading - .001f * exit->heading_mrad);
        float entry_mm = path[f->bend_entry].station_mm;
        float progress = (station_mm - entry_mm) / (exit->station_mm - entry_mm);
        if (progress >= .70f && station_mm - exit->station_mm <= 170.f) {
            int direction = path[f->bend_entry].turning;
            float remaining = direction * f->exit_heading_error;
            float forward_rate = fmaxf(0.f, direction * rate);
            float predicted = remaining - COURSE_EXIT_PREDICTION_S * forward_rate;
            float weight = clip((progress - .70f) / .30f, 0.f, 1.f);
            float aligned = clip(COURSE_EXIT_YAW_KP * predicted, -2.5f, 4.f);
            float yaw_limit = fmaxf(0.f, 16.f * predicted);
            if (station_mm < exit->station_mm) {
                /* Late inside the bend: taper forward yaw toward the exit tangent. */
                float blended = mix(direction * omega, aligned, weight);
                omega = direction * fminf(blended, mix(18.f, yaw_limit, weight));
            } else if (predicted < 0.f || forward_rate > COURSE_EXIT_YAW_RAD_S) {
                /* Past geometric exit but still rotating too fast or overshot: actively damp. */
                float damped = fminf(direction * omega, predicted < 0.f ? aligned : yaw_limit);
                omega = direction * damped;
            }
            float settling = clip(fmaxf(fabsf(remaining) / .14f,
                                        fabsf(rate) / 1.7f), 0.f, 1.f);
            mix_target = fmaxf(mix_target, settling * .65f);
        }
    }
    float mix_step = seconds / COURSE_TURN_MIX_S;
    f->turn_mix += clip(mix_target - f->turn_mix, -mix_step, mix_step);
    return omega;
}

static int corner_range_mm(int elbow_y) {
    static const int range_mm[]={550,428,342,278,228,189,156,129,107,87,70,56,44};
    int row=elbow_y<0?0:elbow_y>119?119:elbow_y;
    int bin=row/10;
    return range_mm[bin]+(range_mm[bin+1]-range_mm[bin])*(row%10)/(bin==11?9:10);
}

static float metres_per_pixel(int row) {
    return .020f / vision_expected_width(row);
}

/* Estimate the visible outlet in the current camera frame and allow only
 * fresh, independently confirmed evidence from this planned bend. */
static float exit_steer(CourseFollower *f, float s, float ground_speed, float rate,
                        unsigned now, float seconds) {
    f->search_bend = 0;
    if (f->bend_id && s >= mix(path[f->bend_entry].station_mm, path[f->bend_exit].station_mm, .65f) &&
        s - path[f->bend_exit].station_mm <= COURSE_EXIT_SEARCH_MM &&
        fabsf(f->exit_heading_error) < .40f) {
        const Knot *exit = &path[f->bend_exit];
        float heading = .001f * exit->heading_mrad;
        float cross = sinf(heading) * (.001f * exit->x_mm - f->x) -
                      cosf(heading) * (.001f * exit->y_mm - f->y);
        float scale = 1.f / cosf(f->exit_heading_error);
        float tangent = tanf(f->exit_heading_error);
        float near_z = .001f * corner_range_mm(98), far_z = .001f * corner_range_mm(58);
        float near_left = cross * scale + near_z * tangent;
        float far_left = cross * scale + far_z * tangent;
        f->exit_near_hint = (int)lroundf(STRAIGHT_CENTRE_X - near_left / metres_per_pixel(98));
        f->exit_far_hint = (int)lroundf(STRAIGHT_CENTRE_X - far_left / metres_per_pixel(58));
        if (f->exit_far_hint >= -8 && f->exit_far_hint < WIDTH + 8) f->search_bend = f->bend_id;
    }

    const CourseExitObservation *obs = &f->exit_observation;
    unsigned age = now - obs->completed_ms;
    float age_s = .001f * age;
    int fresh = f->search_bend && obs->bend_id == f->search_bend && obs->frame &&
                obs->stripe.far_support && age <= COURSE_EXIT_FRAME_MS &&
                fabsf(rate) * age_s <= .21f && ground_speed * age_s <= .10f;
    if (obs->frame != f->exit_frame && obs->bend_id == f->search_bend && f->search_bend) {
        f->exit_frame = obs->frame;
        if (fresh) {
            float relative = atan2f((STRAIGHT_CENTRE_X-obs->stripe.far_x)*metres_per_pixel(58) -
                                    (STRAIGHT_CENTRE_X-obs->stripe.near_x)*metres_per_pixel(98),
                                    .001f*(corner_range_mm(58)-corner_range_mm(98)));
            float observed = obs->heading_mdeg * (3.14159265f / 180000.f) + relative;
            float expected = 3.14159265f - .001f * path[f->bend_exit].heading_mrad;
            float innovation = wrap_angle(observed - expected);
            if (fabsf(innovation) <= .26f) {
                unsigned gap = obs->completed_ms - f->exit_good_ms;
                int agrees = f->exit_good_bend == f->search_bend && gap > 0u && gap <= 180u &&
                             fabsf(wrap_angle(innovation - f->exit_good_innovation)) <= .13f;
                f->exit_frames = agrees ? 2u : 1u;
                f->exit_good_bend = f->search_bend;
                f->exit_good_ms = obs->completed_ms;
                f->exit_good_innovation = innovation;
                f->exit_innovation = innovation;
                f->exit_near_error = clip((f->exit_near_hint - obs->stripe.near_x) * .01f, -.15f, .15f);
                f->exit_near_measured = obs->stripe.near_support > 0;
            } else {
                f->exit_frames = 0;
                f->exit_good_bend = 0;
            }
        } else {
            f->exit_frames = 0;
        }
    }
    if (!fresh) f->exit_frames = 0;
    if (!f->exit_frames) f->exit_near_measured = 0;
    float weight = f->exit_frames == 2 ? 1.f : f->exit_frames ? .35f : 0.f;
    f->exit_visual_weight += clip(weight - f->exit_visual_weight, -seconds / .03f, seconds / .06f);
    float lateral = f->exit_near_measured && f->exit_frames == 2 ? f->exit_near_error : 0.f;
    return f->exit_visual_weight * (clip(4.f * f->exit_innovation, -.6f, .6f) + lateral);
}

/* Keep recovering speed provisional until the body and the line agree.
 * The forward/backward wheel limits in the compiled table still apply. */
static float exit_speed(CourseFollower *f, float s, float table_speed, float rate,
                        float ground_speed, RouteView v, int fresh_line, float seconds) {
    f->exit_speed_stage = 0;
    if (!f->bend_id) return table_speed;
    const Knot *exit = &path[f->bend_exit];
    float entry = path[f->bend_entry].station_mm;
    float from_exit = s - exit->station_mm;
    if (s < mix(entry, exit->station_mm, .70f)) return table_speed;
    float recovery_speed = scaled_speed(.001f * exit->speed_mm_s);
    int steady = fabsf(f->exit_heading_error) <= COURSE_EXIT_HEADING_RAD &&
                 fabsf(rate) <= COURSE_EXIT_YAW_RAD_S;
    if (steady && f->exit_frames) f->exit_speed_stage = 1;
    if (steady && f->exit_frames >= 2 && f->exit_near_measured) {
        f->exit_speed_stage = 2;
        if (from_exit >= 0.f) f->exit_released = 1;
    }
    if (from_exit > COURSE_EXIT_SEARCH_MM && !f->exit_released && steady && fresh_line &&
        v.valid == 1 && v.support >= 42 && v.elbow_y < 0 && v.side_y < 0 &&
        abs(v.near_x - v.far_x) < 9) {
        f->exit_released = 1;
        f->exit_speed_stage = 2;
    }
    if (from_exit > COURSE_EXIT_SEARCH_MM && f->exit_released)
        return fminf(table_speed, f->speed_command + COURSE_EXIT_ACCEL_MPS2 * seconds);

    float cap = table_speed;
    if (f->exit_speed_stage == 0) cap = fminf(cap, recovery_speed);
    if (f->exit_speed_stage == 1) cap = fminf(cap, 1.25f * recovery_speed);
    if (!path[f->edge].turning && f->next_bend < LAST) {
        float to_next = .001f * (path[f->next_bend].station_mm - s);
        float lead = .001f * COURSE_RELOC_MAX_MM + COURSE_EXIT_PREDICTION_S * ground_speed;
        float next_speed = scaled_speed(.001f * path[f->next_bend].speed_mm_s);
        float next_cap = sqrtf(next_speed*next_speed +
                              2.f * COURSE_LINK_BRAKE_MPS2 * fmaxf(0.f, to_next - lead));
        cap = fminf(cap, next_cap);
    }
    float max_accel = f->exit_speed_stage == 2 ? COURSE_EXIT_ACCEL_MPS2 : COURSE_EXIT_EARLY_ACCEL_MPS2;
    return fminf(cap, f->speed_command + max_accel * seconds);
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
    upcoming_bend(f);
    int phase=edge->turning?PIVOT : edge->completed==BENDS?FINAL_LINE:
              path[f->next_bend].station_mm-s<320?APPROACH:STRAIGHT;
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
        /* 阶段 3.1：直道末段检测到可靠左拐角时，按针孔地面投影距对纵向弧长 s 做每弯一次的有界重定位 */
        if(fresh_line && !edge->turning && phase!=PIVOT && f->next_bend>f->edge && f->next_bend<LAST &&
           path[f->next_bend].turning>0 && f->relocalized_bend!=edge->completed && v.valid==1 &&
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
    begin_bend(f,r);
    upcoming_bend(f);
    phase=edge->turning?PIVOT : edge->completed==BENDS?FINAL_LINE:
          path[f->next_bend].station_mm-s<320?APPROACH:STRAIGHT;
    if (phase != r->phase) r->age_ms = 0;
    r->corners = edge->completed;
    r->phase = phase;
    r->age_ms += dt;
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
    float yaw_rate = yaw_cdps / 5729.58f;
    omega = settle_yaw(f,s,angle,yaw_rate,omega,seconds);
    omega = clip(omega + exit_steer(f,s,ground_speed,yaw_rate,now,seconds), -18.f, 18.f);
    float table_speed = scaled_speed(ref.speed);
    float next_speed = scaled_speed(next.speed);
    float target_speed = exit_speed(f,s,table_speed,yaw_rate,ground_speed,v,fresh_line,seconds);
    float wheel_max_rps = NUMBERED_WHEEL_LIMIT_MRPS * .001f;
    float yaw_wheel_rps = fabsf(omega) * half_track / circumference;
    target_speed = fminf(target_speed, fmaxf(.05f,wheel_max_rps-yaw_wheel_rps)*rolling_per_rev);
    f->target_rps = target_speed / rolling_per_rev;
    float yaw_room = fmaxf(0.f,fminf(f->target_rps-.05f,wheel_max_rps-f->target_rps));
    float max_yaw = yaw_room * circumference / half_track;
    omega = clip(omega,-max_yaw,max_yaw);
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
    float diff_rps = omega * half_track / circumference;
    float raw_accel = target_speed < table_speed - .01f
                    ? (target_speed - f->speed_command) / (seconds * rolling_per_rev)
                    : (next_speed - table_speed) * ground_speed / (.015f * rolling_per_rev);
    f->accel_rps2 = clip(raw_accel,-400.f,500.f);
    f->speed_command = target_speed;
    goal[0] = (int)(1000.f * clip(f->target_rps-diff_rps,.05f,wheel_max_rps));
    goal[1] = (int)(1000.f * clip(f->target_rps+diff_rps,.05f,wheel_max_rps));
    r->left_command=goal[0]; r->right_command=goal[1];
}

/* Track mean encoder speed with feedforward and PI. Allocate differential
 * effort separately from measured yaw, within per-wheel traction limits. */
void course_allocate(CourseFollower *f,int yaw_cdps,int cv,int budget,int dt,int duty[2]) {
    float u = f->turn_mix;
    float wheel_gain = mix(COURSE_MEAN_GAIN_STRAIGHT, COURSE_MEAN_GAIN_PIVOT, u);
    float motor_tau = mix(COURSE_MOTOR_TAU_STRAIGHT_S, COURSE_MOTOR_TAU_PIVOT_S, u);
    float supply = COURSE_NOMINAL_VOLTAGE_CV / fmaxf(cv,COURSE_MIN_VOLTAGE_COMP_CV);
    float mean = (f->target_rps + motor_tau * f->accel_rps2 +
                  .85f * (f->target_rps - f->mean_rps) + 3.f * f->speed_integral) * supply / wheel_gain
                 + u * COURSE_PIVOT_FEED_OFFSET;
    float requested_mean = mean;
    mean=clip(mean,0.f,COURSE_MAX_MEAN_DUTY);
    float car_speed=clip((f->mean_rps-8.f)/32.f,0,1);
    float turn_gain=COURSE_YAW_GAIN_PIVOT_BASE-COURSE_YAW_GAIN_PIVOT_SLOPE*car_speed;
    float turn_tau=COURSE_YAW_TAU_PIVOT_BASE_S+COURSE_YAW_TAU_PIVOT_SLOPE_S*car_speed;
    float rate=yaw_cdps/5729.58f;
    float correction=f->yaw_slope+12.f*(f->yaw_goal-rate);
#if MYGO_ENABLE_YAW_ESO
    correction-=f->eso_dist;
#endif
    float turn_diff=(f->yaw_goal+turn_tau*correction)*supply/turn_gain-COURSE_OFFSET_PIVOT*mean;
    float straight_diff=(f->yaw_goal+COURSE_YAW_TAU_STRAIGHT_S*correction)*supply/
                        COURSE_YAW_GAIN_STRAIGHT-COURSE_OFFSET_STRAIGHT*mean;
    float total = .001f * (float)(budget < 0 ? 0 : budget);
    float wheel_cap = fminf(COURSE_MAX_WHEEL_DUTY, total);
    float straight_cap = fminf(wheel_cap, COURSE_STRAIGHT_DIFF_SPAN);
    /* Prioritize feasible yaw differential under both single-wheel and battery budgets. */
    float diff = mix(clip(straight_diff,-straight_cap,straight_cap),
                     clip(turn_diff,-wheel_cap,wheel_cap),u);
    diff = clip(diff,-wheel_cap,wheel_cap);
    float mean_lo = .5f * fabsf(diff);
    float mean_hi = fminf(.5f * total, COURSE_MAX_WHEEL_DUTY - .5f * fabsf(diff));
    mean = clip(mean, mean_lo, mean_hi);
    float error = f->target_rps - f->mean_rps;
    if ((error < 0.f && mean <= requested_mean + .0005f) ||
        (error > 0.f && mean >= requested_mean - .0005f))
        f->speed_integral = clip(f->speed_integral + error * (.001f*dt),-1.5f,1.5f);
    int d0 = (int)(1000.f * (mean - .5f * diff) + .5f);
    int d1 = (int)(1000.f * (mean + .5f * diff) + .5f);
    if (d0 < 0) d0 = 0; else if (d0 > 750) d0 = 750;
    if (d1 < 0) d1 = 0; else if (d1 > 750) d1 = 750;
    if (d0 + d1 > budget) {
        int excess = d0 + d1 - budget;
        if (d0 >= d1) d0 = d0 > excess ? d0 - excess : 0;
        else d1 = d1 > excess ? d1 - excess : 0;
    }
    duty[0] = d0;
    duty[1] = d1;
}

int course_drs_eligible(const CourseFollower *f,const RouteControl *r) {
#if MYGO_ENABLE_DRS
    if(!f || !r || !f->initialized || r->phase!=STRAIGHT || f->next_bend<=f->edge || f->next_bend>=LAST)
        return 0;
    if(f->bend_id && !f->exit_released) return 0;
    int s=path[f->edge].station_mm;
    int to_bend=path[f->next_bend].station_mm-s;
    int since_exit=f->bend_id?(s-path[f->bend_exit].station_mm):COURSE_DRS_EXIT_MM+1;
    return to_bend>COURSE_DRS_LEAD_MM && since_exit>COURSE_DRS_EXIT_MM;
#else
    (void)f;
    (void)r;
    return 0;
#endif
}
