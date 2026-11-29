/* Route state machine. Positive wheel counts mean vehicle-forward on both sides. */
enum Phase { WAIT, STRAIGHT, APPROACH, PIVOT, FINAL_LINE, PARKED, FAULT };
/* Positive wheel targets in thousandths of a wheel revolution per second. */
enum { STRAIGHT_SPEED=8000, APPROACH_SPEED=3000, GAP_SPEED=2100, MAX_WHEEL_SPEED=9600 };
enum Fault { KEY_STOP=1, VOLTAGE, NO_CAMERA, NO_LINE, NO_PROGRESS, DISTANCE, TIME_LIMIT, WRONG_WAY,
             PAD_FAULT, MOTOR_CLOCK, DRIVE_EXPIRED, IMU_LOST, TURN_LIMIT, FAN_SIGNAL };
typedef struct RouteControl {
    int phase, fault, age_ms, motion_ms, left0, right0, approach_count;
    int confirmations, misses, no_motion, last_left, last_right, fresh;
    int press_state, press_ms, released_ms, seen_branch, guide_horizon_ms;
    int left_command, right_command;
    int yaw_goal, heading_mdeg, pivot_start_mdeg;
    int corners, origin, first_leg, bottom_entry, return_leg, finish_at;
    int partial_ms;
    int preview_row, preview_ms, preview_odo;
    int arc_margin; /* latched at turn entry, mrps above the low-voltage base */
    int exit_near,exit_far; /* previous independently captured outgoing stripe */
    int paired_edges; /* 1 stripe, 2 object envelope + far stem, 3 consistent VSYNC pair */
    int guide_heading,guide_distance;
    short unseen_ms, trim_cdps;
} RouteControl;

enum { BRIDGE_MS=390, CAUTIOUS_MS=360, ARC_MS=280, BRIDGE_COUNTS=9200 };
/* Same evidence age and travel budget in the camera decision and wheel loop.
   Nonzero reasons are exported in the upper bits of each motor trace. */
static int guide_limit(const RouteControl *s,int age,int odo){
    if(s->unseen_ms<0)return 1;
    if(age>s->guide_horizon_ms)return 2;
    int distance=odo-s->guide_distance;
    int straight=s->guide_horizon_ms==BRIDGE_MS;
    /* A nearly stationary forward chassis can settle a few encoder edges
       backwards. Keep the origin fixed so cumulative reverse travel expires. */
    int reverse_tolerance=(s->phase==STRAIGHT || s->phase==FINAL_LINE)?42:0;
    if(distance< -reverse_tolerance || distance>(straight?BRIDGE_COUNTS:4800))return 3;
    int angle=s->heading_mdeg-s->pivot_start_mdeg;
    if(s->phase==PIVOT && (angle>103000 || angle< -18000))return 4;
    return magnitude_i(s->heading_mdeg-s->guide_heading)>(s->phase==PIVOT?35000:straight?18000:14000)?4:0;
}
/* A confirmed corner exit can supply the first straight reference, too. */
static void remember_heading(RouteControl *s,RouteView v,int odo){
    s->guide_distance=odo;
    s->guide_heading=s->heading_mdeg;
    int trustworthy=v.valid>1 || (v.valid==1 && v.support>=20);
    int reference=(s->phase==STRAIGHT || s->phase==FINAL_LINE)?STRAIGHT_CENTRE_X:48;
    int aligned=magnitude_i(v.near_x-v.far_x)<=12 && magnitude_i(v.near_x-reference)<=19;
    int through=v.elbow_y<0 && (v.side_y<0 || v.valid==3) && !s->preview_row;
    s->guide_horizon_ms=aligned && through && v.valid!=4?BRIDGE_MS:CAUTIOUS_MS;
    s->unseen_ms=trustworthy && v.elbow_y<0?0:-1;
}
/* Only a newly measured, matching upper stripe from TWO camera fields can
   use this gate. The last full stripe is a fixed anchor across a symbol. */
static int upper_guide_in_range(const RouteControl *s,RouteView next,int proof,int anchor_odo,
                                int anchor_far,int anchor_ms,int odo,int last_view_ms){
    int travel=odo-anchor_odo,dx=magnitude_i(next.far_x-anchor_far);
    if(anchor_ms>1100 || travel<0 || dx>18)return 0;
    if(travel<=8500)return 1;
    /* At the printed battery a measured intermediate view was 3,489 counts
       behind the car. Bound this step AND the total trip from the full line. */
    int since_view=odo-s->guide_distance;
    int rotation=magnitude_i(s->heading_mdeg-s->guide_heading);
    if(travel>8500+4209 || s->guide_distance<=anchor_odo || since_view<0 ||
       last_view_ms>500 || s->unseen_ms<0 || dx>10 || rotation>8000)return 0;
    if(since_view<=4209)return 1;
    /* At full cruise two fields can cover more than one wheel revolution
       between camera decisions. Require matching robust upper-field fits. */
    return proof==9 && since_view<=3*4209/2 && last_view_ms<=320 && dx<=5 && rotation<=4000;
}
/* Only a fresh VSYNC pair can advance this history. The full stripe provides
   the entry direction and a fixed travel bound across the printed gap. */
typedef struct {
    unsigned tick;
    int odo,far_x,heading,samples;
    unsigned renewals;
} UpperHistory;

static int accept_upper_pair(UpperHistory *h,const RouteControl *s,RouteView v,int proof,
                             int entry_odo,int entry_near,int entry_far,int anchor_ms,
                             int odo,int last_view_ms,unsigned tick,unsigned ticks_per_ms,int heading){
    if((proof!=8 && proof!=9) || v.valid!=4 || v.elbow_y>=0 || v.side_y>=0 || s->preview_row)return 0;
    if(h->samples && h->tick==tick)return 0;
    int acquired=upper_guide_in_range(s,v,proof,entry_odo,entry_far,anchor_ms,odo,last_view_ms);
    /* Original near/far centres average rows 88..109 and 48..70. Project to
       the upper measurement near row 46, with a corridor for perspective. */
    int expected=entry_far+(entry_far-entry_near)/3;
    int step=odo-h->odo,travel=odo-entry_odo;
    int same=h->samples && tick!=h->tick && (tick-h->tick)/ticks_per_ms<=500 &&
             step>=0 && step<=6300 && magnitude_i(v.far_x-h->far_x)<=8 &&
             magnitude_i(heading-h->heading)<=8000;
    if(!acquired){
        if(!same || h->samples<2 || travel<0 || travel>6*4209 ||
           magnitude_i(v.far_x-expected)>14 || magnitude_i(entry_near-entry_far)>18)return 0;
        h->renewals++;
    }
    h->samples=same?2:1;
    h->tick=tick;h->odo=odo;h->far_x=v.far_x;h->heading=heading;
    return 1;
}
static int outer_corner(RouteView v){
    return v.valid==1 && v.elbow_y>=62 && v.elbow_y<=96 && v.diode_y<0;
}
/* Mean distance in right-wheel counts, including the measured L/R CPR difference. */
static int lap_odo(int left,int right){
    return (left+left/4002*207+(left%4002)*207/4002+right)/2;
}
/* Last ground run lost the line 22.67 wheel revolutions after the first exit.
   Use the measured left edge only to schedule braking. A turn needs vision. */
static int second_bend_zone(RouteControl *s,int odo){
    if(s->corners!=1)return 0;
    int travel=odo-lap_odo(s->left0,s->right0);
    return travel>=18*4209 && travel<=26*4209;
}
static void enter_phase(RouteControl *s,int phase,int left,int right){
    s->phase=phase;s->left0=left;s->right0=right;s->age_ms=0;s->no_motion=0;
    s->misses=0;s->confirmations=0;s->last_left=left;s->last_right=right;
    s->left_command=0;s->right_command=0;s->yaw_goal=0;
    s->preview_row=0;s->preview_ms=351;
    s->unseen_ms=-1;s->trim_cdps=0;s->partial_ms=0;
    if(phase==PIVOT)s->pivot_start_mdeg=s->heading_mdeg;
}
static void trip(RouteControl *s,int why){
    s->fault=why;s->phase=FAULT;s->left_command=s->right_command=0;
}
static int line_yaw(int near_x,int far_x){
    return bound((48-near_x)*80+(48-far_x)*210,-10000,10000);
}
static void steering(RouteControl *s,RouteView v){
    int desired=line_yaw(v.near_x,v.far_x);
    if(s->phase==STRAIGHT || s->phase==FINAL_LINE){
        /* Lateral displacement and line tangent have different meanings. A
           parallel displaced stripe still requires a steering correction. */
        int offset=STRAIGHT_CENTRE_X-v.near_x, tangent=v.near_x-v.far_x;
        /* SoberUp steering dead zone: small, aligned image errors call for
           gyro damping alone. Use the tangent to brake a return to centre. */
        int lateral=offset-bound(offset,-2,2);
        desired=bound(225*lateral+420*tangent+s->trim_cdps,-10000,10000);
        if(magnitude_i(offset)<=2 && magnitude_i(tangent)<=1)desired=0;
    }
    s->yaw_goal+=(desired-s->yaw_goal)*2/3;
    /* Wheel targets in thousandths of a revolution per second. Hand-pivot
       calibration gives ~14.4 mrps per wheel for each deg/s of body yaw. */
    int base=STRAIGHT_SPEED;
    int odo=lap_odo(s->last_left,s->last_right);
    int measured=cruise_stripe(v);
    if(s->phase==APPROACH || v.elbow_y>=55 || (v.valid>1 && !measured) ||
       (s->phase==STRAIGHT && (s->preview_ms<=350 || second_bend_zone(s,odo))))base=APPROACH_SPEED;
    if(s->corners){
        int since_exit=odo-lap_odo(s->left0,s->right0);
        base=bound(3200+since_exit/2,2200,base);
        int reference=(s->phase==STRAIGHT || s->phase==FINAL_LINE)?STRAIGHT_CENTRE_X:48;
        if(!measured || base<STRAIGHT_SPEED)
            base=bound(9800-200*magnitude_i(v.near_x-reference),2200,base);
    }
    if(s->phase==FINAL_LINE)
        base=bound(1250+(s->finish_at-odo)/2,1250,base);
    if(!measured && (v.valid==4 || (v.diode_y>=0 && v.support<40)))base=bound(base,1,GAP_SPEED);
    if(measured && base==STRAIGHT_SPEED){
        /* A measured straight can remain parallel to the path while offset.
           Let the differential steer it, reserving braking for a large error. */
        int lateral=magnitude_i(v.near_x-STRAIGHT_CENTRE_X);
        int ahead=magnitude_i(v.far_x-STRAIGHT_CENTRE_X);
        base-=bound((lateral>ahead?lateral:ahead)-12,0,16)*320;
    }else base=bound(base-magnitude_i(s->yaw_goal)/4,1250,base);
    int diff=s->yaw_goal*144/1000;
    s->left_command=bound(base-diff,250,MAX_WHEEL_SPEED);s->right_command=bound(base+diff,250,MAX_WHEEL_SPEED);
}
/* Project the measured rotation 70 ms forward. The camera qualifies the exit;
   gyro and wheel feedback can reduce curvature between camera decisions. */
static void rolling_left(RouteControl *s,int yaw_cdps,int dt){
    int angle=s->heading_mdeg-s->pivot_start_mdeg;
    int projected=angle+bound(yaw_cdps,0,22000)*7/10;
    int desired=s->confirmations?line_yaw(s->exit_near,s->exit_far):
        bound((92000-projected)/4,2800,13500+3*s->arc_margin);
    int step=110*(dt>12?12:dt); /* cdps per ms; limits steering change only */
    s->yaw_goal+=bound(desired-s->yaw_goal,-step,step);
    int difference=s->yaw_goal*288/1000;
    /* Earlier common-speed reduction tightens the arc with both wheels moving.
       The differential component remains under rate feedback. */
    int base=2350+s->arc_margin-bound(angle-12000,0,63000)/50;
    s->left_command=bound(base-(difference*5>>3),600,MAX_WHEEL_SPEED);
    s->right_command=bound(s->left_command+difference,300,MAX_WHEEL_SPEED);

}
/* Common entry point for the camera path and the 5 ms encoder clock.
   Camera must have already confirmed the corner before either can call it. */
static void begin_left(RouteControl *s,int left,int right,int cv){
    int odo=lap_odo(left,right);
    switch(s->corners){
    case 0:s->first_leg=odo-s->origin;break;
    case 1:s->bottom_entry=odo;break;
    case 2:
        /* Bottom edge is a full width between equivalent corner entries.
           Subtract the top-edge distance already driven before corner 1. */
        s->return_leg=odo-s->bottom_entry-s->first_leg;
        if(s->return_leg<12000 || s->return_leg>600000){trip(s,DISTANCE);return;}
        break;
    case 3:s->finish_at=odo+s->return_leg;break;
    }
    enter_phase(s,PIVOT,left,right);
    s->arc_margin=bound((cv-745)*10,0,500);
    s->guide_heading=s->heading_mdeg;s->guide_distance=odo;
    s->guide_horizon_ms=ARC_MS;s->unseen_ms=0;
    rolling_left(s,0,5);
}
static __attribute__((noinline,noclone)) void route_decide_timed(RouteControl *s,RouteView v,int captured,int pressed,int cv,int dt,int left,int right,int torque_applied,int view_age_ms){
    int prev_l=s->left_command,prev_r=s->right_command;
    int prior_drive=prev_l||prev_r;
    s->left_command=s->right_command=0;
    if(s->phase>=PARKED)return;
    int line=captured && v.valid, power=cv>=720 && cv<=1260;
    if(s->phase==WAIT){
        s->fresh=captured && v.valid==1 && power?bound(s->fresh+1,0,3):0;
        if(s->fresh<2){s->press_state=s->released_ms=s->press_ms=0;return;}
        if(!s->press_state && !pressed){
            s->released_ms=bound(s->released_ms+dt,0,500);
            if(s->released_ms>=300)s->press_state=1;
        }else if(s->press_state==1 && pressed){s->press_state=2;s->press_ms=0;}
        else if(s->press_state==2 && pressed){s->press_ms=bound(s->press_ms+dt,0,500);}
        else if(s->press_state==2 && !pressed){
            if(s->press_ms>=40){enter_phase(s,STRAIGHT,left,right);s->motion_ms=0;s->origin=lap_odo(left,right);}
            else s->press_state=1;
        }
        return;
    }
    if(pressed){trip(s,KEY_STOP);return;}
    if(!power){trip(s,VOLTAGE);return;}
    s->motion_ms+=dt;s->age_ms+=dt;
    if(s->motion_ms>180000 || s->age_ms>65000){trip(s,TIME_LIMIT);return;}
    int dl=left-s->left0,dr=right-s->right0,mean=(dl+dr)/2;
    if(prior_drive && torque_applied && magnitude_i(left-s->last_left)+magnitude_i(right-s->last_right)<8)s->no_motion++;
    else s->no_motion=0;
    s->last_left=left;s->last_right=right;
    int odo=lap_odo(left,right);
    if(s->phase==FINAL_LINE && odo>=s->finish_at){enter_phase(s,PARKED,left,right);return;}
    if(s->no_motion>16){trip(s,NO_PROGRESS);return;}
    if(s->phase!=PIVOT && (dl < -550 || dr < -550)){trip(s,WRONG_WAY);return;}
    if(s->phase==STRAIGHT && mean>600000){trip(s,DISTANCE);return;}
    if(s->phase==STRAIGHT && (!s->corners || mean>8000)){
        int advance=odo-s->preview_odo;
        s->preview_ms+=dt; /* bounded by the 180 s run timeout */
        if(s->preview_ms>350 || advance<0 || advance>5000 ||
           v.diode_y>=0 || (v.elbow_y<0 && (v.side_y>=0 || (line && v.support>=45))))s->preview_row=0;
        int eligible=captured && v.diode_y<0;
        /* A short incoming stripe may no longer qualify for straight steering.
           At corner one require a genuine earlier elbow and forward row motion. */
        int first_arm=!s->corners && s->preview_row>=62 && v.elbow_y>=92 &&
                      v.elbow_y>=s->preview_row+4;
        int late=!line && (first_arm || (v.elbow_y>=100 && second_bend_zone(s,odo)));
        if(eligible && s->preview_row && advance>=60 && (late || (outer_corner(v) &&
           v.elbow_y+5>=s->preview_row))){
            /* The approach uses the raw L/R mean. Half of one wheel turn
               is (4002 + 4209) / 4 = 2053 counts in these units. */
            int previous=bound(6391-(v.elbow_y-66)*140,1400,7100)-600;
            s->approach_count=bound(previous-2053,0,previous);
            enter_phase(s,APPROACH,left,right);
            if(!s->approach_count){begin_left(s,left,right,cv);return;}
            if(line)steering(s,v);else s->left_command=s->right_command=GAP_SPEED;
            return;
        }
        if(eligible && line && ((v.valid==1 && v.elbow_y>=36 && v.elbow_y<=96) ||
           (v.side_y<0 && v.support>=23 && v.support<=35 && magnitude_i(v.near_x-48)<12 &&
            second_bend_zone(s,odo)))){
            /* A centred, shortening stem is a weak cue only near the measured
               second bend. A later frame still has to show a left arm. */
            if(!s->preview_row || advance>=60){
                s->preview_row=v.elbow_y>=36?v.elbow_y:1;
                s->preview_odo=odo;s->preview_ms=0;
            }
        }
    }
    int following=s->phase==STRAIGHT || s->phase==FINAL_LINE;
    if(following){
        /* A fresh double-field upper stripe is measured guidance.
           Its independent history/odometry bounds are checked in drive.h.
           Single-field partials and predictions still expire. */
        if(line && (v.valid==1 || v.valid==3 || v.valid==4 || v.valid==PAIRED_GAP || v.valid==COMPONENT_STEM))s->partial_ms=0;
        else if((s->partial_ms+=dt)>900){trip(s,NO_LINE);return;}
    }
    if(!captured || (following && !line)){
        s->confirmations=0;
        ++s->misses;
        if(following && captured && v.elbow_y>=0)s->unseen_ms=-1;
        if(following && s->unseen_ms>=0){
            s->unseen_ms=bound(view_age_ms,0,10000);
            if(guide_limit(s,view_age_ms,odo)){
                trip(s,captured?NO_LINE:NO_CAMERA);return;
            }
            /* Gyro holds the last measured straight heading. Never restart
               a stopped wheel pair on a prediction alone. */
            if(prior_drive){
                int base=bound((prev_l+prev_r)/2,1,s->guide_horizon_ms==BRIDGE_MS?GAP_SPEED:1400);
                s->yaw_goal=bound((s->guide_heading-s->heading_mdeg)/4,-2600,2600);
                int diff=s->yaw_goal*144/1000;
                s->left_command=bound(base-diff,1,MAX_WHEEL_SPEED);
                s->right_command=bound(base+diff,1,MAX_WHEEL_SPEED);
            }
        }else if(s->phase==PIVOT && !captured && prior_drive){
            /* A camera timeout cannot confirm an exit. Continue an already
               measured arc briefly, with hard gyro and encoder limits. */
            int angle=s->heading_mdeg-s->pivot_start_mdeg;
            if(angle>112000 || angle< -18000)trip(s,TURN_LIMIT);
            else if(dr-dl>13300 || dr-dl< -450)trip(s,DISTANCE);
            else if(!guide_limit(s,view_age_ms,odo)){
                s->left_command=prev_l;s->right_command=prev_r;
            }else trip(s,NO_CAMERA);
        }else if(s->phase==APPROACH && prior_drive && s->misses==1 &&
                 dt<=180 && mean<s->approach_count && magnitude_i(dl-dr)<=4000){
            s->left_command=bound(prev_l,1,GAP_SPEED);
            s->right_command=bound(prev_r,1,GAP_SPEED);
        }else if(s->misses>=4)trip(s,captured?NO_LINE:NO_CAMERA);
        return;
    }
    s->misses=0;
    if(following && line){
        remember_heading(s,v,odo);
        int offset=STRAIGHT_CENTRE_X-v.near_x;
        if(v.valid==1 && v.support>=40 && v.side_y<0 && v.diode_y<0 &&
           s->unseen_ms==0 && s->guide_horizon_ms==BRIDGE_MS && magnitude_i(v.near_x-v.far_x)<=4 &&
           magnitude_i(offset)>2 && magnitude_i(offset)<=12){
            s->trim_cdps=bound(s->trim_cdps+offset*bound(dt,1,120)/32,-350,350);
        }else s->trim_cdps=s->trim_cdps*3/4;
    }
    switch(s->phase){
    case STRAIGHT:
        if(v.side_y>=0 && v.elbow_y<0)s->seen_branch=1;
        steering(s,v);
        break;
    case APPROACH:
        if(magnitude_i(dl-dr)>4000 || s->age_ms>26000){trip(s,DISTANCE);return;}
        if(mean>=s->approach_count){begin_left(s,left,right,cv);return;}
        if(line)steering(s,v);else{s->yaw_goal=0;s->left_command=s->right_command=GAP_SPEED;}
        break;
    case PIVOT:{
        s->guide_heading=s->heading_mdeg;s->guide_distance=odo;
        s->guide_horizon_ms=ARC_MS;s->unseen_ms=0;
        int turn=dr-dl;
        int angle=s->heading_mdeg-s->pivot_start_mdeg;
        if(turn< -450 || turn>15000 || s->age_ms>20000){trip(s,DISTANCE);return;}
        if(angle < -18000 || angle>112000){trip(s,TURN_LIMIT);return;}
        int same_stripe=s->confirmations && magnitude_i(v.near_x-s->exit_near)<=10 &&
                        magnitude_i(v.far_x-s->exit_far)<=10;
        /* One printed feature above the far measurement band can coexist with
           an outgoing stripe. Only a clean, earlier field can seed the pair. */
        int near_error=magnitude_i(v.near_x-48),far_error=magnitude_i(v.far_x-48);
        int clean=v.side_y<0 && v.diode_y<0;
        int remote=same_stripe && angle>=80000 && ((v.side_y<0)!=(v.diode_y<0)) &&
                         v.side_y<48 && v.diode_y<48 &&
                         v.elbow_y<0 && near_error<magnitude_i(s->exit_near-48) &&
                         far_error<=magnitude_i(s->exit_far-48);
        int seed_only=!s->confirmations && turn<=13300 && v.support==47;
        int paired=s->paired_edges && angle>=75000 && near_error<=39 && far_error<=34;
        if(angle>=70000 && turn>=4500 && v.valid==1 && (paired || ((v.support>=48 || seed_only) &&
           (clean || remote) &&
           near_error<=34 && far_error<=26)) &&
           magnitude_i(v.near_x-v.far_x)<13){
            if(same_stripe || (s->paired_edges==MATCHING_FIELDS && angle>=80000 && angle<=102000)){
                int exit_yaw=s->yaw_goal;
                ++s->corners;
                enter_phase(s,s->corners==4?FINAL_LINE:STRAIGHT,left,right);
                remember_heading(s,v,odo);
                s->yaw_goal=exit_yaw;
                steering(s,v);
            }else if(!s->confirmations || turn<=13300){
                s->confirmations=1;s->exit_near=v.near_x;s->exit_far=v.far_x;
                rolling_left(s,0,0);
            }else trip(s,DISTANCE);
            return;
        }
        if(turn>13300){trip(s,DISTANCE);return;}
        s->confirmations=0;rolling_left(s,0,0);
        break;}
    case FINAL_LINE:
        steering(s,v);break;
    }
}
#ifndef FEATURE_TARGET
/* Simulator callers can supply inter-decision times without a hardware STM. */
static inline void route_decide(RouteControl *s,RouteView v,int captured,int pressed,int cv,int dt,int left,int right,int torque){
    int age=(s->unseen_ms>0?s->unseen_ms:0)+dt;
    route_decide_timed(s,v,captured,pressed,cv,dt,left,right,torque,age);
    if(s->phase==PIVOT && !captured && s->unseen_ms>=0)s->unseen_ms=bound(age,0,10000);
}
#endif
