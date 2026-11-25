/* Route state machine. Positive wheel counts mean vehicle-forward on both sides. */
enum Phase { WAIT, STRAIGHT, APPROACH, PIVOT, FINAL_LINE, PARKED, FAULT };
/* Positive wheel targets in thousandths of a wheel revolution per second. */
enum { STRAIGHT_SPEED=8000, APPROACH_SPEED=3000, GAP_SPEED=2100, MAX_WHEEL_SPEED=9600 };
enum Fault { KEY_STOP=1, VOLTAGE, NO_CAMERA, NO_LINE, NO_PROGRESS, DISTANCE, TIME_LIMIT, WRONG_WAY,
             PAD_FAULT, MOTOR_CLOCK, DRIVE_EXPIRED, IMU_LOST, TURN_LIMIT, FAN_SIGNAL };
typedef struct {
    int phase, fault, age_ms, motion_ms, left0, right0, approach_count;
    int confirmations, misses, no_motion, last_left, last_right, fresh;
    int press_state, press_ms, released_ms, seen_branch, diode_at_start;
    int left_command, right_command;
    int yaw_goal, heading_mdeg, pivot_start_mdeg;
    int corners, origin, first_leg, bottom_entry, return_leg, finish_at;
    int partial_ms;
    int preview_row, preview_ms, preview_odo;
    int arc_margin; /* latched at turn entry, mrps above the low-voltage base */
    int exit_near,exit_far; /* previous independently captured outgoing stripe */
} RouteControl;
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
    s->yaw_goal+=(desired-s->yaw_goal)*2/3;
    /* Wheel targets in thousandths of a revolution per second. Hand-pivot
       calibration gives ~14.4 mrps per wheel for each deg/s of body yaw. */
    int base=STRAIGHT_SPEED;
    int odo=lap_odo(s->last_left,s->last_right);
    if(s->phase==APPROACH || v.elbow_y>=55 || v.valid==2 ||
       (s->phase==STRAIGHT && (s->preview_ms<=350 || second_bend_zone(s,odo))))base=APPROACH_SPEED;
    if(s->corners){
        int since_exit=odo-lap_odo(s->left0,s->right0);
        base=bound(3200+since_exit/2,2200,base);
        base=bound(9800-200*magnitude_i(v.near_x-48),2200,base);
    }
    if(s->phase==FINAL_LINE)
        base=bound(1250+(s->finish_at-odo)/2,1250,base);
    base=bound(base-magnitude_i(s->yaw_goal)/4,1250,base);
    int diff=s->yaw_goal*144/1000;
    s->left_command=bound(base-diff,250,MAX_WHEEL_SPEED);s->right_command=bound(base+diff,250,MAX_WHEEL_SPEED);
}
/* Project the measured rotation 70 ms forward. The camera qualifies the exit;
   gyro and wheel feedback can reduce curvature between camera decisions. */
static void rolling_left(RouteControl *s,int yaw_cdps,int dt){
    int angle=s->heading_mdeg-s->pivot_start_mdeg;
    int projected=angle+bound(yaw_cdps,0,18000)*7/10;
    int desired=s->confirmations?line_yaw(s->exit_near,s->exit_far):
        bound((92000-projected)/5,2800,10000+3*s->arc_margin);
    int step=80*(dt>12?12:dt); /* cdps per ms; limits steering change only */
    s->yaw_goal+=bound(desired-s->yaw_goal,-step,step);
    int difference=s->yaw_goal*288/1000;
    /* Forward travel must also taper as the yaw rate falls at the corner. */
    int base=2600+s->arc_margin-bound(angle-30000,0,45000)/50;
    s->left_command=bound(base-(difference*5>>3),650,MAX_WHEEL_SPEED);
    s->right_command=s->left_command+difference;
}
static void route_decide(RouteControl *s,RouteView v,int captured,int pressed,int cv,int dt,int left,int right,int torque_applied){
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
            s->approach_count=bound(11991-(v.elbow_y-66)*140,5000,12700)-3200;
            enter_phase(s,APPROACH,left,right);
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
        if(line && v.valid==1)s->partial_ms=0;
        else if((s->partial_ms+=dt)>900){trip(s,NO_LINE);return;}
    }
    if(!captured || (following && !line)){
        s->confirmations=0;
        if(++s->misses>=4)trip(s,captured?NO_LINE:NO_CAMERA);
        else if(s->misses<=2 && dt<=100 && following){
            /* Carry the last ratio at reduced speed for up to two brief gaps. */
            s->left_command=prev_l*3/4;s->right_command=prev_r*3/4;s->yaw_goal=s->yaw_goal*3/4;
        }
        return;
    }
    s->misses=0;
    switch(s->phase){
    case STRAIGHT:
        if(v.side_y>=0 && v.elbow_y<0)s->seen_branch=1;
        steering(s,v);
        break;
    case APPROACH:
        if(magnitude_i(dl-dr)>4000 || s->age_ms>26000){trip(s,DISTANCE);return;}
        if(mean>=s->approach_count){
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
            rolling_left(s,0,5);return;
        }
        if(line)steering(s,v);else{s->yaw_goal=0;s->left_command=s->right_command=GAP_SPEED;}
        break;
    case PIVOT:{
        int turn=dr-dl;
        int angle=s->heading_mdeg-s->pivot_start_mdeg;
        if(turn< -450 || turn>15000 || s->age_ms>20000){trip(s,DISTANCE);return;}
        if(angle < -18000 || angle>112000){trip(s,TURN_LIMIT);return;}
        if(angle>=70000 && turn>=4500 && v.valid==1 && v.support>=48 &&
           v.side_y<0 && v.diode_y<0 &&
           magnitude_i(v.near_x-48)<=34 && magnitude_i(v.far_x-48)<=26 &&
           magnitude_i(v.near_x-v.far_x)<13){
            if(s->confirmations && magnitude_i(v.near_x-s->exit_near)<=10 &&
               magnitude_i(v.far_x-s->exit_far)<=10){
                int exit_yaw=s->yaw_goal;
                ++s->corners;
                enter_phase(s,s->corners==4?FINAL_LINE:STRAIGHT,left,right);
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
