/**
 * @file outer_lap.c
 * @brief 外圈赛道状态机、直道循迹、入弯逼近、陀螺仪滚动左转及丢线航向桥接实现。
 *
 * 状态流转：
 *   WAIT (静置校准 + S3 按键释放起步)
 *     -> STRAIGHT (直道巡航，含拐角预检测与第二弯防失线减速)
 *     -> APPROACH (按 elbow_y 估算余距逼近)
 *     -> PIVOT (rolling_left 滚动左转，结合 70ms 前瞻与两帧/双场出弯确认)
 *     -> [完成第 1~3 弯回到 STRAIGHT；完成第 4 弯进入 FINAL_LINE -> PARKED]
 *   任意运行阶段出现越界均调用 trip() 锁死进入 FAULT。
 */
#include "outer_lap.h"
#include "outer_lap_params.h"
#include "control_math.h"

/* ==================== 丢线航向桥接与上沿历史校验 ==================== */

/* 相机决策与 5 ms 轮速环共用的盲走安全预算：超时、超距或偏离锁定航向过多立即切断。
 * 返回值：0=允许继续；1=不可桥接(unseen_ms<0)；2=超时；3=超里程/倒溜；4=偏角超限。 */
int guide_limit(const RouteControl *s,int age,int odo){
    if(s->unseen_ms<0)return 1;
    if(age>s->guide_horizon_ms)return 2;
    int distance=odo-s->guide_distance;
    int straight=s->guide_horizon_ms==BRIDGE_MS;
    /* 近乎静止的直道车体可能因机械回弹倒退几个编码器沿；保留固定原点以拦截累积倒滑 */
    int reverse_tolerance=(s->phase==STRAIGHT || s->phase==FINAL_LINE)?42:0;
    if(distance< -reverse_tolerance || distance>(straight?BRIDGE_COUNTS:CAUTIOUS_COUNTS))return 3;
    int angle=s->heading_mdeg-s->pivot_start_mdeg;
    if(s->phase==PIVOT && (angle>103000 || angle< -18000))return 4;
    return magnitude_i(s->heading_mdeg-s->guide_heading)>(s->phase==PIVOT?35000:straight?18000:14000)?4:0;
}

/* 记录当前可靠引导线对应的航向与里程锚点，并判定后续丢线时采用长桥接(480ms/280mm)还是谨慎桥接(420ms/200mm) */
void remember_heading(RouteControl *s,RouteView v,int odo){
    s->guide_distance=odo;
    s->guide_heading=s->heading_mdeg;
    int trustworthy=v.valid>1 || (v.valid==1 && v.support>=20);
    int reference=(s->phase==STRAIGHT || s->phase==FINAL_LINE)?STRAIGHT_CENTRE_X:48;
    int aligned=magnitude_i(v.near_x-v.far_x)<=12 && magnitude_i(v.near_x-reference)<=19;
    int through=v.elbow_y<0 && (v.side_y<0 || v.valid==3 || v.valid==COMPONENT_STEM || v.valid==PAIRED_GAP) && !s->preview_row;
    s->guide_horizon_ms=aligned && through && v.valid!=4?BRIDGE_MS:CAUTIOUS_MS;
    s->unseen_ms=trustworthy && v.elbow_y<0?0:-1;
}

/* 限制从最后一次完整白线锚点出发，经双场上沿拟合跨过印刷元件的最大距离与偏角 */
static int upper_guide_in_range(const RouteControl *s,RouteView next,int proof,int anchor_odo,
                                int anchor_far,int anchor_ms,int odo,int last_view_ms){
    int travel=odo-anchor_odo,dx=magnitude_i(next.far_x-anchor_far);
    if(anchor_ms>1100 || travel<0 || dx>18)return 0;
    if(travel<=8500)return 1;
    /* 超过 8500 计数后（如跨过长条印刷电池），进一步约束最近一次有效视图后的步长与航向漂移 */
    int since_view=odo-s->guide_distance;
    int rotation=magnitude_i(s->heading_mdeg-s->guide_heading);
    if(travel>8500+RIGHT_COUNTS_PER_REV || s->guide_distance<=anchor_odo || since_view<0 ||
       last_view_ms>500 || s->unseen_ms<0 || dx>10 || rotation>8000)return 0;
    if(since_view<=RIGHT_COUNTS_PER_REV)return 1;
    /* 全速巡航时两场间可能超过 1 圈，此时仅放行高置信度的双场上沿直线拟合 (proof==9) */
    return proof==9 && since_view<=3*RIGHT_COUNTS_PER_REV/2 && last_view_ms<=320 && dx<=5 && rotation<=4000;
}

int accept_upper_pair(UpperHistory *h,const RouteControl *s,RouteView v,int proof,
                      int entry_odo,int entry_near,int entry_far,int anchor_ms,
                      int odo,int last_view_ms,unsigned tick,unsigned ticks_per_ms,int heading){
    if((proof!=8 && proof!=9) || v.valid!=4 || v.elbow_y>=0 || v.side_y>=0 || s->preview_row)return 0;
    if(h->samples && h->tick==tick)return 0;
    int acquired=upper_guide_in_range(s,v,proof,entry_odo,entry_far,anchor_ms,odo,last_view_ms);
    /* 将近/远中心连线按透视比例投射到第 46 行附近，用于超长元件区续期校验 */
    int expected=entry_far+(entry_far-entry_near)/3;
    int step=odo-h->odo,travel=odo-entry_odo;
    int same=h->samples && tick!=h->tick && (tick-h->tick)/ticks_per_ms<=500 &&
             step>=0 && step<=6300 && magnitude_i(v.far_x-h->far_x)<=8 &&
             magnitude_i(heading-h->heading)<=8000;
    if(!acquired){
        if(!same || h->samples<2 || travel<0 || travel>6*RIGHT_COUNTS_PER_REV ||
           magnitude_i(v.far_x-expected)>14 || magnitude_i(entry_near-entry_far)>18)return 0;
        h->renewals++;
    }
    h->samples=same?2:1;
    h->tick=tick;h->odo=odo;h->far_x=v.far_x;h->heading=heading;
    return 1;
}

/* ==================== 里程换算、阶段切换与故障保护 ==================== */

/* 外圈左拐角基本判据：完整白线、拐角行号在 [62, 96]、且非三角形二极管干扰 */
int outer_corner(RouteView v){
    return v.valid==1 && v.elbow_y>=62 && v.elbow_y<=96 && v.diode_y<0;
}

/* 计算以右轮计数为基准的归一化平均里程（补偿左右轮实测 CPR 差异） */
int lap_odo(int left,int right){
    return (left + left/LEFT_COUNTS_PER_REV*ODOMETRY_CPR_DELTA +
            (left%LEFT_COUNTS_PER_REV)*ODOMETRY_CPR_DELTA/LEFT_COUNTS_PER_REV + right)/2;
}

/* 第 1 弯出口后 18~26 转内提前切入预减速，防止高速冲过第 2 弯前断线区 */
static int second_bend_zone(RouteControl *s,int odo){
    if(s->corners!=1)return 0;
    int travel=odo-lap_odo(s->left0,s->right0);
    return travel>=SECOND_BEND_MIN_REV*RIGHT_COUNTS_PER_REV && travel<=SECOND_BEND_MAX_REV*RIGHT_COUNTS_PER_REV;
}

void enter_phase(RouteControl *s,int phase,int left,int right){
    s->phase=phase;s->left0=left;s->right0=right;s->age_ms=0;s->no_motion=0;
    s->misses=0;s->confirmations=0;s->last_left=left;s->last_right=right;
    s->left_command=0;s->right_command=0;s->yaw_goal=0;
    s->preview_row=0;s->preview_ms=351;
    s->unseen_ms=-1;s->trim_cdps=0;s->partial_ms=0;
    if(phase==PIVOT)s->pivot_start_mdeg=s->heading_mdeg;
}

void trip(RouteControl *s,int why){
    s->fault=why;s->phase=FAULT;s->left_command=s->right_command=0;
}

/* ==================== 直道循迹与弯道滚动左转控制 ==================== */

/* 通用循线偏航率映射：近端权重 80 + 远端权重 210（单位 cdps，左偏为正） */
static int line_yaw(int near_x,int far_x){
    return bound((48-near_x)*80+(48-far_x)*210,-10000,10000);
}

/* 直道 / 逼近 / 末段差速转向控制：计算目标偏航率 yaw_goal 与基准前进速度，并映射为左右轮目标转速 */
static void steering(RouteControl *s,RouteView v){
    SpeedProfile prof=mygo_active_speed_profile();
    int desired=line_yaw(v.near_x,v.far_x);
    if(s->phase==STRAIGHT || s->phase==FINAL_LINE){
        /* 区分横向偏置(offset)与线切线斜率(tangent)，叠加双 PD 二次非线性项以适应高速纠偏 */
        int offset=STRAIGHT_CENTRE_X-v.near_x, tangent=v.near_x-v.far_x;
        /* ±2 像素死区内不输出图像偏航目标，仅靠底层陀螺仪阻尼保持直行 */
        int lateral=offset-bound(offset,-2,2);
        int nonlinear=lateral*magnitude_i(lateral)*prof.kp2_gain;
        desired=bound(225*lateral+420*tangent+nonlinear+s->trim_cdps,-10000,10000);
        if(magnitude_i(offset)<=2 && magnitude_i(tangent)<=1)desired=0;
    }
    s->yaw_goal+=(desired-s->yaw_goal)*2/3;

    /* 基准车速规划：手转标定系数约 14.4 mrps / (deg/s) -> yaw_goal * 144 / 1000 */
    int base=STRAIGHT_SPEED;
    int odo=lap_odo(s->last_left,s->last_right);
    int measured=cruise_stripe(v);
    if(s->phase==APPROACH || v.elbow_y>=55 || (v.valid>1 && !measured) ||
       (s->phase==STRAIGHT && (s->preview_ms<=350 || second_bend_zone(s,odo))))base=APPROACH_SPEED;
    if(s->corners){
        /* 刚出弯时由基准起步速平滑加速，并根据横向误差动态限速 */
        int since_exit=odo-lap_odo(s->left0,s->right0);
        int exit_floor=STRAIGHT_SPEED>15000?APPROACH_SPEED:3200;
        base=bound(exit_floor+since_exit/2,GAP_SPEED,base);
        int reference=(s->phase==STRAIGHT || s->phase==FINAL_LINE)?STRAIGHT_CENTRE_X:48;
        if(!measured || base<STRAIGHT_SPEED)
            base=bound(MAX_WHEEL_SPEED-200*magnitude_i(v.near_x-reference),GAP_SPEED,base);
    }
    if(s->phase==FINAL_LINE)
        base=bound(1250+(s->finish_at-odo)/2,1250,base);
    /* 双场上沿拟合 (valid=4) 或低支撑度二极管附近限速到 GAP_SPEED */
    if(!measured && (v.valid==4 || (v.diode_y>=0 && v.support<40)))base=bound(base,1,GAP_SPEED);
    if(measured && base==STRAIGHT_SPEED){
        /* 可靠直道上允许小幅平行偏移全速通过，仅当近/远偏离 > 12 像素才明显降速 */
        int lateral=magnitude_i(v.near_x-STRAIGHT_CENTRE_X);
        int ahead=magnitude_i(v.far_x-STRAIGHT_CENTRE_X);
        base-=bound((lateral>ahead?lateral:ahead)-12,0,16)*(STRAIGHT_SPEED>15000?900:320);
    }else base=bound(base-magnitude_i(s->yaw_goal)/4,1250,base);

    int diff=s->yaw_goal*144/1000;
    s->left_command=bound(base-diff,250,MAX_WHEEL_SPEED);
    s->right_command=bound(base+diff,250,MAX_WHEEL_SPEED);
}

/* PIVOT 阶段 5 ms 滚动左转控制：
 *   - 将当前角速度向前预测 70 ms (yaw_cdps * 0.7)，按剩余角度规划目标角速度 (上限 13500 + 3*arc_margin)；
 *   - 已看到疑似出弯线 (confirmations>0) 时提前切换为追踪出弯线姿态；
 *   - 转过 12° 后逐步收紧公共前进速度，在两轮均保持正转的前提下减小转弯半径。 */
void rolling_left(RouteControl *s,int yaw_cdps,int dt){
    int angle=s->heading_mdeg-s->pivot_start_mdeg;
    int projected=angle+bound(yaw_cdps,0,22000)*7/10;
    int desired=s->confirmations?line_yaw(s->exit_near,s->exit_far):
        bound((92000-projected)/4,2800,13500+3*s->arc_margin);
    int step=110*(dt>12?12:dt); /* 角速度目标斜率限制 (cdps/ms) */
    s->yaw_goal+=bound(desired-s->yaw_goal,-step,step);
    int difference=s->yaw_goal*288/1000;
    int base=MYGO_DEFAULT_TURN_BASE_MRPS+s->arc_margin-bound(angle-12000,0,63000)/50;
    s->left_command=bound(base-(difference*5>>3),600,MAX_WHEEL_SPEED);
    s->right_command=bound(s->left_command+difference,300,MAX_WHEEL_SPEED);
}

/* 切入 PIVOT 左转弯道：第 1/2/3 弯分别记录矩形各边里程用于第 4 弯后准确停在起点 */
void begin_left(RouteControl *s,int left,int right,int cv){
    int odo=lap_odo(left,right);
    switch(s->corners){
    case 0:s->first_leg=odo-s->origin;break;
    case 1:s->bottom_entry=odo;break;
    case 2:
        /* 下底边长等于两等价弯道入口间全宽；减去第 1 弯前已行驶的顶边前半段，得到第 4 弯后应走的剩余直道长 */
        s->return_leg=odo-s->bottom_entry-s->first_leg;
        if(s->return_leg<12000 || s->return_leg>600000){trip(s,DISTANCE);return;}
        break;
    case 3:s->finish_at=odo+s->return_leg;break;
    }
    enter_phase(s,PIVOT,left,right);
    s->arc_margin=bound((cv-745)*10,0,500);
    s->guide_heading=s->heading_mdeg;s->guide_distance=odo;
    s->guide_horizon_ms=ARC_MS;s->unseen_ms=0;
    rolling_left(s,0,WHEEL_PERIOD_MS);
}

/* ==================== 主视觉状态机决策入口 ==================== */

void route_decide_timed(RouteControl *s,RouteView v,int captured,int pressed,int cv,int dt,int left,int right,int torque_applied,int view_age_ms){
    int prev_l=s->left_command,prev_r=s->right_command;
    int prior_drive=prev_l||prev_r;
    s->left_command=s->right_command=0;
    if(s->phase>=PARKED)return;

    int line=captured && v.valid, power=cv>=720 && cv<=1260;

    /* 1. WAIT 阶段：连续两帧看见有效引导线且电压正常后，等待 S3 松开 >=300ms 再按下 >=40ms 后松手发车 */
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

    /* 2. 全局运行时保护：急停按键、电压越界、整圈/单阶段超时、堵转、异常反转、末段到达终点 */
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

    /* 3. STRAIGHT 阶段拐角预检与两帧递进确认：防止单帧反光或出弯瞬间误判 */
    if(s->phase==STRAIGHT && (!s->corners || mean>8000)){
        int advance=odo-s->preview_odo;
        s->preview_ms+=dt;
        if(s->preview_ms>350 || advance<0 || advance>5000 ||
           v.diode_y>=0 || (v.elbow_y<0 && (v.side_y>=0 || (line && v.support>=45))))s->preview_row=0;
        int eligible=captured && v.diode_y<0;
        int first_arm=!s->corners && s->preview_row>=62 && v.elbow_y>=92 &&
                      v.elbow_y>=s->preview_row+4;
        int late=!line && (first_arm || (v.elbow_y>=100 && second_bend_zone(s,odo)));
        if(eligible && s->preview_row && advance>=60 && (late || (outer_corner(v) &&
           v.elbow_y+5>=s->preview_row))){
            SpeedProfile prof=mygo_active_speed_profile();
            int previous=bound(APPROACH_COUNTS_AT_REFERENCE-(v.elbow_y-APPROACH_REFERENCE_ROW)*APPROACH_COUNTS_PER_ROW,
                               APPROACH_MIN_COUNTS,APPROACH_MAX_COUNTS)-APPROACH_BRAKE_COUNTS;
            int min_brake=mygo_braking_counts(STRAIGHT_SPEED,APPROACH_SPEED,prof.decel_rps2);
            s->approach_count=bound(previous-APPROACH_HALF_REV_COUNTS,0,previous);
            if(min_brake>s->approach_count && min_brake<=APPROACH_MAX_COUNTS)s->approach_count=min_brake;
            enter_phase(s,APPROACH,left,right);
            if(!s->approach_count){begin_left(s,left,right,cv);return;}
            if(line)steering(s,v);else s->left_command=s->right_command=GAP_SPEED;
            return;
        }
        if(eligible && line && ((v.valid==1 && v.elbow_y>=36 && v.elbow_y<=96) ||
           (v.side_y<0 && v.support>=23 && v.support<=35 && magnitude_i(v.near_x-48)<12 &&
            second_bend_zone(s,odo)))){
            if(!s->preview_row || advance>=60){
                s->preview_row=v.elbow_y>=36?v.elbow_y:1;
                s->preview_odo=odo;s->preview_ms=0;
            }
        }
    }

    /* 4. 局部/预测引导线计时与丢线陀螺仪桥接 */
    int following=s->phase==STRAIGHT || s->phase==FINAL_LINE;
    if(following){
        /* 完整白线或经过双场交叉验证的几何特征清零 partial_ms，纯单场预测线累计超过 900ms 停机 */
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
            /* 在安全预算内利用陀螺仪保持上一次实测直道航向（严禁重启已停止的轮组） */
            if(prior_drive){
                int base=bound((prev_l+prev_r)/2,1,s->guide_horizon_ms==BRIDGE_MS?GAP_SPEED:1400);
                s->yaw_goal=bound((s->guide_heading-s->heading_mdeg)/4,-2600,2600);
                int diff=s->yaw_goal*144/1000;
                s->left_command=bound(base-diff,1,MAX_WHEEL_SPEED);
                s->right_command=bound(base+diff,1,MAX_WHEEL_SPEED);
            }
        }else if(s->phase==PIVOT && !captured && prior_drive){
            /* 弯内偶发相机超时：在航向和轮差预算内短暂延续当前弧线，但不允许在无图像时确认出弯 */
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

    /* 5. 有效图像帧分支处理 */
    s->misses=0;
    if(following && line){
        remember_heading(s,v,odo);
        int offset=STRAIGHT_CENTRE_X-v.near_x;
        /* 仅在无交叉/无拐角/高支撑度的稳态直道上积累慢速偏心积分 trim_cdps */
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
        int near_error=magnitude_i(v.near_x-48),far_error=magnitude_i(v.far_x-48);
        int clean=v.side_y<0 && v.diode_y<0;
        /* 出弯前方远处仅出现单一印刷特征干扰时，若此前已有干净首帧确认且本帧更居中，仍允许通过 */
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

/* 离线回放与主机单元测试兼容包装（不依赖硬件时间戳，按 dt 推算视图年龄） */
void route_decide(RouteControl *s,RouteView v,int captured,int pressed,int cv,int dt,int left,int right,int torque_applied){
    int age=(s->unseen_ms>0?s->unseen_ms:0)+dt;
    route_decide_timed(s,v,captured,pressed,cv,dt,left,right,torque_applied,age);
    if(s->phase==PIVOT && !captured && s->unseen_ms>=0)s->unseen_ms=bound(age,0,10000);
}
