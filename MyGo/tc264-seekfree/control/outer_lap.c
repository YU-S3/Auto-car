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
    int distance=odo-s->guide_distance;
    int straight=s->guide_horizon_ms==BRIDGE_MS;
    /* 低速爬行尚未走出 60 mm 时给予 BRIDGE_MS (420 ms) 宽限，防止在灯泡/电感区慢速爬行误超时 */
    int time_limit=(!straight && distance>=0 && distance<mygo_mm_to_counts(60))?BRIDGE_MS:s->guide_horizon_ms;
    if(age>time_limit)return 2;
    /* 近乎静止的直道车体可能因机械回弹倒退几个编码器沿；保留固定原点以拦截累积倒滑 */
    int reverse_tolerance=(s->phase==STRAIGHT || s->phase==FINAL_LINE)?42:0;
    if(distance< -reverse_tolerance || distance>(straight?BRIDGE_COUNTS:CAUTIOUS_COUNTS))return 3;
    int dir=(s->turn_dir<0)?-1:1;
    int angle=(s->heading_mdeg-s->pivot_start_mdeg)*dir;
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
    s->exit_lock_ms=0;s->yaw_td_err=0;
    if(!s->turn_dir)s->turn_dir=1;
    if(phase==PIVOT)s->pivot_start_mdeg=s->heading_mdeg;
}

void trip(RouteControl *s,int why){
    s->fault=why;s->phase=FAULT;s->left_command=s->right_command=0;
}

/* ==================== 直道循迹与双向干练滚动转弯控制 ==================== */

/* 通用循线偏航率映射：近端权重 80 + 远端权重 210（单位 cdps，左偏为正） */
static int line_yaw(int near_x,int far_x){
    return bound((48-near_x)*80+(48-far_x)*210,-10000,10000);
}

/* 此外圈从上边向左起步。里程用于预减速和排除过早的路口候选，起转仍需视觉确认。 */
static int remaining_straight_counts(const RouteControl *s,int odo){
    /* Start-to-first corner, then the next three outer legs, in mm. */
    static const int leg_mm[]={1850,1880,5200,1880};
    int exit_allowance_mm=s->corners?90:0;
    int traveled=odo-lap_odo(s->left0,s->right0);
    return mygo_mm_to_counts(leg_mm[s->corners]-exit_allowance_mm)-traveled;
}

static int corner_speed_cap(const RouteControl *s, int odo){
    if(s->phase==FINAL_LINE || s->corners<0 || s->corners>=4)return MAX_WHEEL_SPEED;
    if(s->phase==APPROACH)return OUTER_APPROACH_CAP_MRPS;
    int remaining=remaining_straight_counts(s,odo)-mygo_mm_to_counts(400);
    if(remaining<=0)return OUTER_APPROACH_CAP_MRPS;
    int lo=OUTER_APPROACH_CAP_MRPS, hi=STRAIGHT_SPEED;
    if(mygo_braking_counts(hi,OUTER_APPROACH_CAP_MRPS,OUTER_BRAKING_RPS2)<=remaining)return hi;
    while(hi-lo>250){
        int mid=lo+(hi-lo)/2;
        if(mygo_braking_counts(mid,OUTER_APPROACH_CAP_MRPS,OUTER_BRAKING_RPS2)<=remaining)lo=mid;
        else hi=mid;
    }
    return lo;
}

static void steering(RouteControl *s,RouteView v,int frame_interval_ms){
    SpeedProfile prof=mygo_active_speed_profile();
    int desired=line_yaw(v.near_x,v.far_x);
    if(s->phase==STRAIGHT || s->phase==FINAL_LINE){
        /* 区分横向偏置(offset)与线切线斜率(tangent)，叠加双 PD 二次非线性项与平滑微分阻尼 */
        int offset=STRAIGHT_CENTRE_X-v.near_x, tangent=v.near_x-v.far_x;
        int err_rate=bound(offset-s->yaw_td_err,-8,8);
        s->yaw_td_err+=(offset-s->yaw_td_err)/2;
        int lateral=offset-bound(offset,-2,2);
        int nonlinear=lateral*magnitude_i(lateral)*prof.kp2_gain;
        desired=bound(225*lateral+420*tangent-40*err_rate+nonlinear+s->trim_cdps,-10000,10000);
        /* 新鲜的直线观测同时给出横偏和切线方向，提前纠正高速横漂。 */
        if(MYGO_HIGH_SPEED_MODE && frame_interval_ms<=OUTER_FAST_FRAME_MS && s->exit_lock_ms==0 && cruise_stripe(v))
            desired=bound(340*lateral+1050*tangent+s->trim_cdps,-10000,10000);

        int head_err=s->std_heading_mdeg-s->heading_mdeg;
        int imu_yaw=bound(head_err/3,-6000,6000);
        if(s->exit_lock_ms>0){
            /* 出弯远端寻线锁定期：60% 远端视觉 + 40% IMU 正交航向拉正，快速回正车身 */
            desired=bound((desired*6+imu_yaw*4)/10,-10000,10000);
        }else if(magnitude_i(offset)<=2 && magnitude_i(tangent)<=1){
            desired=0;
        }
        /* IMU ±15° 航向护栏：若车身偏离正交主轴 >15° 且视觉仍在同向继续拉偏或无修正，强行拉回 */
        if(magnitude_i(head_err)>MYGO_STRAIGHT_IMU_GUARD_MDEG &&
           (desired==0 || (desired>0)!=(head_err>0))){
            desired=imu_yaw;
        }
    }
    s->yaw_goal+=(desired-s->yaw_goal)*2/3;

    /* 基准车速规划：手转标定系数约 14.4 mrps / (deg/s) -> yaw_goal * 144 / 1000 */
    int base=STRAIGHT_SPEED;
    int odo=lap_odo(s->last_left,s->last_right);
    int measured=cruise_stripe(v);
    if(s->phase==APPROACH || v.elbow_y>=55 || (v.valid>1 && !measured) ||
       (s->phase==STRAIGHT && (s->preview_ms<=350 || second_bend_zone(s,odo))))base=APPROACH_SPEED;
    if (MYGO_HIGH_SPEED_MODE && (s->phase==APPROACH ||
        (s->phase==STRAIGHT && (s->preview_row || v.elbow_y>=36))))
        base=bound(base,1,OUTER_APPROACH_CAP_MRPS);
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

    if(MYGO_HIGH_SPEED_MODE)base=bound(base,1,corner_speed_cap(s,odo));
    if(MYGO_HIGH_SPEED_MODE && s->corners && s->exit_lock_ms>0){
        /* Progressively reopen the speed range on a newly captured exit stripe. */
        int advance=odo-s->exit_lock_odo;
        int limit=5200+bound(advance,0,25000)/2;
        if(!measured || magnitude_i(v.far_x-STRAIGHT_CENTRE_X)>12)limit=5200;
        base=bound(base,1,limit);
    }
    /* Limit travel per visual update, including the final straight. */
    if(MYGO_HIGH_SPEED_MODE && (s->phase==STRAIGHT || s->phase==FINAL_LINE)){
        int period_ms=bound(frame_interval_ms,1,500);
        int travel_mm=OUTER_FRAME_TRAVEL_MM;
        if(period_ms<=OUTER_FAST_FRAME_MS && measured && !s->preview_row && v.elbow_y<0 &&
           magnitude_i(v.near_x-STRAIGHT_CENTRE_X)<=14 && magnitude_i(v.far_x-STRAIGHT_CENTRE_X)<=14)
            travel_mm=OUTER_CLEAR_FRAME_TRAVEL_MM;
        int observable_speed=bound(travel_mm*1000000/(72*period_ms),3000,STRAIGHT_SPEED);
        base=bound(base,1,observable_speed);
    }
    int diff=s->yaw_goal*144/1000;
    s->left_command=bound(base-diff,250,MAX_WHEEL_SPEED);
    s->right_command=bound(base+diff,250,MAX_WHEEL_SPEED);
}

/* PIVOT 阶段高频双向滚动转弯控制：
 *   - 围绕绝对正交目标航向 (std_heading_mdeg + turn_dir * 90000) 规划角速度，消除弯间累积偏差；
 *   - 加入 50 ms 陀螺仪前瞻 (yaw_cdps / 2) 与末段 <12° 主动收敛；
 *   - 转过 10° 后收紧公共车速并放低内侧轮正转下限，缩小转弯半径。 */
void rolling_turn(RouteControl *s,int yaw_cdps,int dt){
    int dir=(s->turn_dir<0)?-1:1;
    int target_heading=s->std_heading_mdeg+dir*90000;
    int rem=(target_heading-s->heading_mdeg)*dir;
    int angle=(s->heading_mdeg-s->pivot_start_mdeg)*dir;
    int dir_yaw=yaw_cdps*dir;
    int projected_rem=rem-bound(dir_yaw,0,36000)/2;

    int desired;
    if(s->confirmations){
        desired=line_yaw(s->exit_near,s->exit_far);
    }else{
        int mag=(rem<12000)?bound(projected_rem*3/10,0,6000)
                            :bound(projected_rem*3/10,3200,MYGO_PIVOT_MAX_YAW_CDPS+3*s->arc_margin);
        if(MYGO_HIGH_SPEED_MODE)
            mag=bound(projected_rem*9/10,rem<12000?0:3200,MYGO_PIVOT_MAX_YAW_CDPS);
        desired=dir*mag;
    }
    int step=(MYGO_HIGH_SPEED_MODE?220:140)*(dt>12?12:dt); /* 角速度目标斜率限制 (cdps/ms) */
    s->yaw_goal+=bound(desired-s->yaw_goal,-step,step);

    int difference=s->yaw_goal*(MYGO_HIGH_SPEED_MODE ? 380 : 288)/1000;
    /* Keep the wheel separation up until the heading approaches the exit. */
    if (MYGO_HIGH_SPEED_MODE)
        difference += difference * bound(projected_rem - 8000,0,32000) / 64000;
    int base=MYGO_DEFAULT_TURN_BASE_MRPS+s->arc_margin-bound(angle-10000,0,70000)/45;
    int inner=bound(base-(magnitude_i(difference)*5>>3),MYGO_PIVOT_INNER_MIN_MRPS,MAX_WHEEL_SPEED);
    /* A forward-only inner wheel keeps the rolling radius small while yaw demand fades. */
    if(MYGO_HIGH_SPEED_MODE)
        inner=bound(magnitude_i(difference)*15/100,MYGO_PIVOT_INNER_MIN_MRPS,MAX_WHEEL_SPEED);
    if(difference>=0){
        s->left_command=inner;
        s->right_command=bound(inner+difference,MYGO_PIVOT_INNER_MIN_MRPS,MAX_WHEEL_SPEED);
    }else{
        s->right_command=inner;
        s->left_command=bound(inner-difference,MYGO_PIVOT_INNER_MIN_MRPS,MAX_WHEEL_SPEED);
    }
}

void rolling_left(RouteControl *s,int yaw_cdps,int dt){
    if(!s->turn_dir)s->turn_dir=1;
    rolling_turn(s,yaw_cdps,dt);
}

/* PIVOT 阶段高频 IMU 快速出弯检查（转过 82° 且进入正交 ±10° 窗口或 30 ms 前瞻越过 89° 时立即出弯）：
 *   - 步进 std_heading_mdeg 并彻底清零 yaw_goal；
 *   - 开启 MYGO_EXIT_FAR_LOCK_MS 远端寻线锁定期并给出一周期平缓直出速度避免零输出顿挫。 */
int pivot_imu_exit_check(RouteControl *s,int yaw_cdps,int left,int right){
    if(s->phase!=PIVOT)return 0;
    int dir=(s->turn_dir<0)?-1:1;
    int dl=left-s->left0, dr=right-s->right0;
    int turn_diff=(dr-dl)*dir;
    int target_heading=s->std_heading_mdeg+dir*90000;
    int turned=(s->heading_mdeg-s->pivot_start_mdeg)*dir;
    int head_err=magnitude_i(s->heading_mdeg-target_heading);
    int rem=(target_heading-s->heading_mdeg)*dir;
    int pred_heading=s->heading_mdeg+yaw_cdps*3/10;
    int pred_turned=(pred_heading-s->pivot_start_mdeg)*dir;
    int pred_err=magnitude_i(pred_heading-target_heading);

    if(turn_diff>=3500 &&
       ((turned>=MYGO_PIVOT_EXIT_ANGLE_MDEG && head_err<=10000) ||
        (turned>=75000 && rem<=8000 && rem>=-10000) ||
        (turned>=78000 && pred_turned>=89000 && pred_err<=6000))){
        int odo=lap_odo(left,right);
        s->std_heading_mdeg=target_heading;
        ++s->corners;
        enter_phase(s,s->corners==4?FINAL_LINE:STRAIGHT,left,right);
        s->yaw_goal=0;
        s->exit_lock_ms=MYGO_EXIT_FAR_LOCK_MS;
        s->exit_lock_odo=odo;
        s->guide_heading=s->std_heading_mdeg;
        s->guide_distance=odo;
        s->guide_horizon_ms=BRIDGE_MS;
        s->unseen_ms=0;
        /* 给出一拍温和的惯导直出指令，避免等待下一视觉周期前轮速归零 */
        int corr=bound((s->std_heading_mdeg-s->heading_mdeg)/3,-3000,3000);
        int diff=corr*144/1000;
        s->left_command=bound(GAP_SPEED-diff,300,MAX_WHEEL_SPEED);
        s->right_command=bound(GAP_SPEED+diff,300,MAX_WHEEL_SPEED);
        return 1;
    }
    return 0;
}

/* 切入双向 PIVOT 弯道（dir=+1 左转，-1 右转） */
void begin_turn(RouteControl *s,int dir,int left,int right,int cv){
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
    s->turn_dir=(dir<0)?-1:1;
    enter_phase(s,PIVOT,left,right);
    s->arc_margin=bound((cv-745)*10,0,500);
    s->guide_heading=s->heading_mdeg;s->guide_distance=odo;
    s->guide_horizon_ms=ARC_MS;s->unseen_ms=0;
    rolling_turn(s,0,WHEEL_PERIOD_MS);
}

/* 切入 PIVOT 左转弯道：第 1/2/3 弯分别记录矩形各边里程用于第 4 弯后准确停在起点 */
void begin_left(RouteControl *s,int left,int right,int cv){
    begin_turn(s,1,left,right,cv);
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
            if(s->press_ms>=40){
                s->std_heading_mdeg=s->heading_mdeg;s->turn_dir=1;
                enter_phase(s,STRAIGHT,left,right);s->motion_ms=0;s->origin=lap_odo(left,right);
            }else s->press_state=1;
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
    /* Use the surveyed leg as a veto for early symbols. Trigger still
     * requires the existing two-observation visual corner confirmation. */
    int arm_corner=1;
    if(MYGO_HIGH_SPEED_MODE && s->corners>=0 && s->corners<4){
        arm_corner=remaining_straight_counts(s,odo)<=mygo_mm_to_counts(280);
    }
    if(s->phase==STRAIGHT && arm_corner && (!s->corners || mean>8000)){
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
            if(MYGO_HIGH_SPEED_MODE){
                /* Row-to-ground lookup in mm from the PC pinhole calibration. */
                static const int range_mm[]={550,428,342,278,228,189,156,129,107,87,70,56,44};
                int row=bound(v.elbow_y,0,119), bin=row/10;
                int range=range_mm[bin]+(range_mm[bin+1]-range_mm[bin])*(row%10)/(bin==11?9:10);
                s->approach_count=mygo_mm_to_counts(bound(range-OUTER_TURN_LEAD_MM,0,450));
            }
            enter_phase(s,APPROACH,left,right);
            if(!s->approach_count){begin_left(s,left,right,cv);return;}
            if(line)steering(s,v,dt);else s->left_command=s->right_command=GAP_SPEED;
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

    /* 4. 局部/预测引导线计时、EXIT_FAR_LOCK 倒计时与丢线陀螺仪桥接 */
    int following=s->phase==STRAIGHT || s->phase==FINAL_LINE;
    if(following){
        if(s->exit_lock_ms>0){
            s->exit_lock_ms=bound(s->exit_lock_ms-dt,0,MYGO_EXIT_FAR_LOCK_MS);
            if(odo-s->exit_lock_odo>=mygo_mm_to_counts(MYGO_EXIT_FAR_LOCK_MM))s->exit_lock_ms=0;
        }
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
            int dir=(s->turn_dir<0)?-1:1;
            int angle=(s->heading_mdeg-s->pivot_start_mdeg)*dir;
            int turn_diff=(dr-dl)*dir;
            if(angle>112000 || angle< -18000)trip(s,TURN_LIMIT);
            else if(turn_diff>MYGO_PIVOT_TURN_DIFF_LIMIT || turn_diff< -450)trip(s,DISTANCE);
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
        /* 仅在无交叉/无拐角/高支撑度的稳态直道上积累慢速偏心积分 trim_cdps，并极慢同步陀螺正交基线温漂 */
        if(v.valid==1 && v.support>=40 && v.side_y<0 && v.diode_y<0 &&
           s->unseen_ms==0 && s->guide_horizon_ms==BRIDGE_MS && magnitude_i(v.near_x-v.far_x)<=4 &&
           magnitude_i(offset)>2 && magnitude_i(offset)<=12){
            s->trim_cdps=bound(s->trim_cdps+offset*bound(dt,1,120)/32,-350,350);
        }else s->trim_cdps=s->trim_cdps*3/4;
        if(v.valid==1 && v.support>=45 && v.side_y<0 && v.diode_y<0 &&
           magnitude_i(v.near_x-v.far_x)<=3 && magnitude_i(offset)<=4 &&
           s->exit_lock_ms==0 && magnitude_i(s->std_heading_mdeg-s->heading_mdeg)<=8000){
            s->std_heading_mdeg+=bound(s->heading_mdeg-s->std_heading_mdeg,-20,20);
        }
    }

    switch(s->phase){
    case STRAIGHT:
        if(v.side_y>=0 && v.elbow_y<0)s->seen_branch=1;
        steering(s,v,dt);
        break;
    case APPROACH:
        if(magnitude_i(dl-dr)>4000 || s->age_ms>26000){trip(s,DISTANCE);return;}
        if(mean>=s->approach_count){begin_left(s,left,right,cv);return;}
        if(line)steering(s,v,dt);else{s->yaw_goal=0;s->left_command=s->right_command=GAP_SPEED;}
        break;
    case PIVOT:{
        s->guide_heading=s->heading_mdeg;s->guide_distance=odo;
        s->guide_horizon_ms=ARC_MS;s->unseen_ms=0;
        int dir=(s->turn_dir<0)?-1:1;
        int turn=(dr-dl)*dir;
        int angle=(s->heading_mdeg-s->pivot_start_mdeg)*dir;
        if(turn< -450 || turn>MYGO_PIVOT_TURN_DIFF_LIMIT+2000 || s->age_ms>20000){trip(s,DISTANCE);return;}
        if(angle < -18000 || angle>112000){trip(s,TURN_LIMIT);return;}
        /* 82° IMU 快速出弯（无需等待两帧视觉确认），并开启 EXIT_FAR_LOCK */
        if(pivot_imu_exit_check(s,0,left,right)){
            if(line && v.elbow_y<0){
                remember_heading(s,v,odo);
                steering(s,v,dt);
            }
            return;
        }
        int same_stripe=s->confirmations && magnitude_i(v.near_x-s->exit_near)<=10 &&
                        magnitude_i(v.far_x-s->exit_far)<=10;
        int near_error=magnitude_i(v.near_x-48),far_error=magnitude_i(v.far_x-48);
        int clean=v.side_y<0 && v.diode_y<0;
        /* 出弯前方远处仅出现单一印刷特征干扰时，若此前已有干净首帧确认且本帧更居中，仍允许通过 */
        int remote=same_stripe && angle>=80000 && ((v.side_y<0)!=(v.diode_y<0)) &&
                         v.side_y<48 && v.diode_y<48 &&
                         v.elbow_y<0 && near_error<magnitude_i(s->exit_near-48) &&
                         far_error<=magnitude_i(s->exit_far-48);
        int seed_only=!s->confirmations && turn<=MYGO_PIVOT_TURN_DIFF_LIMIT && v.support==47;
        int paired=s->paired_edges && angle>=75000 && near_error<=39 && far_error<=34;
        int single_clean_exit=angle>=78000 && clean && near_error<=28 && far_error<=20;
        if(angle>=70000 && turn>=4500 && v.valid==1 && (paired || ((v.support>=48 || seed_only) &&
           (clean || remote) &&
           near_error<=34 && far_error<=26)) &&
           magnitude_i(v.near_x-v.far_x)<13){
            if(same_stripe || single_clean_exit || (s->paired_edges==MATCHING_FIELDS && angle>=80000 && angle<=102000)){
                s->std_heading_mdeg+=dir*90000;
                ++s->corners;
                enter_phase(s,s->corners==4?FINAL_LINE:STRAIGHT,left,right);
                remember_heading(s,v,odo);
                s->yaw_goal=0; /* 禁止将弯内角速度目标带入直道 */
                s->exit_lock_ms=MYGO_EXIT_FAR_LOCK_MS;
                s->exit_lock_odo=odo;
                steering(s,v,dt);
            }else if(!s->confirmations || turn<=MYGO_PIVOT_TURN_DIFF_LIMIT){
                s->confirmations=1;s->exit_near=v.near_x;s->exit_far=v.far_x;
                rolling_turn(s,0,0);
            }else trip(s,DISTANCE);
            return;
        }
        if(turn>MYGO_PIVOT_TURN_DIFF_LIMIT){trip(s,DISTANCE);return;}
        s->confirmations=0;rolling_turn(s,0,0);
        break;}
    case FINAL_LINE:
        steering(s,v,dt);break;
    }
}

/* 离线回放与主机单元测试兼容包装（不依赖硬件时间戳，按 dt 推算视图年龄） */
void route_decide(RouteControl *s,RouteView v,int captured,int pressed,int cv,int dt,int left,int right,int torque_applied){
    int age=(s->unseen_ms>0?s->unseen_ms:0)+dt;
    route_decide_timed(s,v,captured,pressed,cv,dt,left,right,torque_applied,age);
    if(s->phase==PIVOT && !captured && s->unseen_ms>=0)s->unseen_ms=bound(age,0,10000);
}
