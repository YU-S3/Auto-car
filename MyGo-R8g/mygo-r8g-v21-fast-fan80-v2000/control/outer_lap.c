/**
 * @file outer_lap.c
 * @brief 照片路线共用的丢线航向桥接、双场上沿历史校验、里程归一化与 S3 发车判定实现。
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
    int through=v.elbow_y<0 && (v.side_y<0 || v.valid==3 || v.valid==COMPONENT_STEM || v.valid==PAIRED_GAP);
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
    if((proof!=8 && proof!=9) || v.valid!=4 || v.elbow_y>=0 || v.side_y>=0)return 0;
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

/* 计算以右轮计数为基准的归一化平均里程（补偿左右轮实测 CPR 差异） */
int lap_odo(int left,int right){
    return (int)lroundf(.5f * (left * (VM_LEFT_M_PER_COUNT/VM_RIGHT_M_PER_COUNT) + right));
}

/* 切换状态机阶段并复位阶段内临时计时与指令 */
void enter_phase(RouteControl *s, int phase, int left, int right)
{
    (void)left;
    (void)right;
    s->phase = phase;
    s->age_ms = 0;
    s->misses = 0;
    s->left_command = 0;
    s->right_command = 0;
    s->yaw_goal = 0;
    s->unseen_ms = -1;
    s->exit_lock_ms = 0;
    if (!s->turn_dir) s->turn_dir = 1;
    if (phase == PIVOT) s->pivot_start_mdeg = s->heading_mdeg;
}

void trip(RouteControl *s,int why){
    s->fault=why;s->phase=FAULT;s->left_command=s->right_command=0;
}

/* 待机阶段连续捕获 2 帧有效白线且电压正常后，等待 S3 松开 >=300 ms 再按下 >=40 ms 并释放发车 */
void route_start_update(RouteControl *s, RouteView view, int captured, int pressed,
                        int cv, int dt)
{
    s->left_command = s->right_command = 0;
    const int power = cv >= 720 && cv <= 1260;
    int centered_far = view.valid == PAIRED_FAR && magnitude_i(view.far_x-STRAIGHT_CENTRE_X)<=8 &&
                       magnitude_i(view.far_x-view.near_x)<=8;
    s->fresh = captured && (view.valid == 1 || centered_far) && power ? bound(s->fresh + 1, 0, 3) : 0;
    route_start_key(s, s->fresh >= 2, pressed, dt);
}

void route_start_key(RouteControl *s, int ready, int pressed, int dt)
{
    if (!ready) {
        s->press_state = s->released_ms = s->press_ms = 0;
        return;
    }

    if (!s->press_state && pressed) s->released_ms = 0;
    if (!s->press_state && !pressed) {
        s->released_ms = bound(s->released_ms + dt, 0, 500);
        if (s->released_ms >= 300) s->press_state = 1;
    } else if (s->press_state == 1 && pressed) {
        s->press_state = 2;
        s->press_ms = 0;
    } else if (s->press_state == 2 && pressed) {
        s->press_ms = bound(s->press_ms + dt, 0, 500);
    } else if (s->press_state == 2 && !pressed) {
        if (s->press_ms >= 40) {
            s->std_heading_mdeg = s->heading_mdeg;
            s->turn_dir = 1;
            enter_phase(s, STRAIGHT, 0, 0);
        } else {
            s->press_state = 1;
        }
    }
}
