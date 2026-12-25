#include "../control/fast_route.h"
#include "../control/pose_history.h"
#include <assert.h>
#include <stdio.h>

#if MYGO_FAST_PLAN_MODE == 4
/* Synthetic camera/encoder observations, using production tick and window logic. */
/* T07/T08 and T22/T23 are opposite short pairs, limited to 2.40 m/s. */
static int opposite4(int idx)
{
    return idx==8 || idx==9 || idx==31 || idx==32;
}
static int compact4(int idx)
{
    return MYGO_FINAL_28CORNER_PLAN[idx].dist_mm<=800;
}

static void tick4(FastRoute *r, FastInput *in, int travel, int heading)
{
    assert(travel >= in->travel_mm);
    in->now += 2u + (unsigned)(travel-in->travel_mm);
    in->travel_mm=travel;
    in->heading_mdeg=heading;
    FastTarget out=fast_route_tick(r,in);
    assert(!out.fault && !r->fault_stopping && !r->fault_code);
    if (r->phase==FAST_ARC) {
        float expected=opposite4(r->step_idx) ? 2.40f : compact4(r->step_idx) ? 3.3f : sqrtf(61.5f*.235f);
        assert(fabsf(out.speed-expected)<.0001f);
    }
}

static void test_short_limits(void)
{
    const int mm[]={717,741,750,798,800,801,1500};
    for (int i=0;i<7;++i) {
        RouteStep s={.action=ROUTE_LEFT,.dist_mm=mm[i]};
        FastRoute r;
        FastInput in={.now=12,.dt_ms=2,.speed=5.0f,.line_fresh=true,.line_near_x=46,.line_far_x=46};
        fast_route_init(&r,&s,1,0,0,10);
        FastTarget out=fast_route_tick(&r,&in);
        assert(fabsf(out.speed-(mm[i]<=800 ? 3.3f : mm[i]==1500 ? 5.0f : sqrtf(14.4525f+21.f*(.801f-.368f-.180f-5.0f*.048f))))<.0001f);
    }
}

static void test_cruise_sight(void)
{
    assert(MYGO_CRUISE_SIGHT_M==1.20f && MYGO_FAST_SPEED_MM_S==5000);
    RouteStep s={.action=ROUTE_RIGHT,.dist_mm=3000};
    FastRoute r;
    FastInput in={.now=12,.dt_ms=2,.speed=5.0f,.travel_mm=500,
                  .line_fresh=true,.line_near_x=46,.line_far_x=46};
    fast_route_init(&r,&s,1,0,0,10);
    FastTarget out=fast_route_tick(&r,&in);
    assert(!out.fault && r.phase==FAST_STRAIGHT);
    assert(vm_brake_envelope(.515f,in.speed,sqrtf(61.5f*.235f),.013f)<4.5f);
    assert(fabsf(out.speed-5.0f)<.0001f);
    puts("PASS Mode 4 cruise: 1.20 m sight, 5.0 m/s target");
}

static void test_crossing_brake_preview(void)
{
    /* 150 mm before each crossing. The visual anchor differs from the map. */
    const int distances[] = {434, 767, 773, 787, 1800};
    const float cruise = fminf(5.0f, vm_brake_envelope(MYGO_CRUISE_SIGHT_M, 5.0f, sqrtf(61.5f*.235f), .013f));
    for (int i = 0; i < 5; ++i) {
        RouteStep steps[] = {{.action=ROUTE_STRAIGHT, .dist_mm=1000},
                             {.action=ROUTE_LEFT, .dist_mm=distances[i]}};
        for (int visual = 0; visual <= 1; ++visual) {
            FastRoute r;
            fast_route_init(&r, steps, 2, 0, 0, 0);
            r.anchored = visual != 0;
            r.anchor_odo_mm = visual ? 1100 : -1;
            FastInput in = {.now=2, .dt_ms=2, .travel_mm=visual ? 950 : 850,
                            .speed=5.0f, .line_fresh=true, .line_near_x=46, .line_far_x=46};
            FastTarget out = fast_route_tick(&r, &in);
            assert(!out.fault && r.phase==FAST_STRAIGHT && r.step_idx==0);
            assert(r.anchored==visual && r.last_trigger_mm==368);
            if (distances[i] <= 800) {
                float expected = vm_brake_envelope(.001f*(150+distances[i]-316), 5.0f, 3.3f, .013f);
                assert(out.speed < cruise && fabsf(out.speed-expected)<.0001f);
            } else {
                assert(fabsf(out.speed-cruise)<.0001f);
            }
        }
    }
    puts("PASS Mode 4 crossing brake: 434/767/773/787 mm, 1800 mm clear, visual and odometry");
}

static void test_final(bool missed)
{
    static const int lengths[]={1500,1053,1488,1900,1470,1244,692,1258,1242,788,1815,1110,2310,1708,4176,767,3919,738,1632,1328,940,2171,434,2204,1831,773,1290,2172,959,787,3784,3070,736,3124,1764,1200,1765,1187,1766,1198,1871,1200};
    static const int topology[]={9,13,13,11,15,3,13,3,11,7,11,13,13,9,13,9,13,13,13,7,3,15,11,7,13,7,7,9,15,9,11,11,11,13,9,13,11,11,9,13,13,5};
    static const char actions[]="RSRRLLSLRLRSSRSRRSRSLSLLSLLRSRRLRSRRRRRSSP";
    FastRoute r;
    FastInput in={.now=10,.dt_ms=2,.speed=5.0f,.wheel_mps={5.0f,5.0f},
                  .line_fresh=true,.line_near_x=46,.line_far_x=46};
    fast_route_init(&r,MYGO_FINAL_28CORNER_PLAN,MYGO_FINAL_28CORNER_STEP_COUNT,0,0,in.now);
    int total=0,turns=0,cross=0,tee=0,x=0,y=0;
    unsigned seq=0;
    assert(r.count==42 && sizeof(actions)==43);
    for (int i=0;i<r.count;++i) {
        const RouteStep *s=r.steps+i;
        assert(r.step_idx==i && r.phase==FAST_STRAIGHT && !r.anchored);
        assert(s->dist_mm==lengths[i] && s->dist_mm>0);
        total+=s->dist_mm;
        int grid=r.grid_heading, center=r.step_base_odo_mm+s->dist_mm;
        int dir=actions[i]=='L' ? 1 : actions[i]=='R' ? -1 : 0;
        int cardinal=((grid/90000)%4+4)%4;
        x+=lengths[i]*(cardinal==3 ? 1 : cardinal==1 ? -1 : 0);
        y+=lengths[i]*(cardinal==2 ? 1 : cardinal==0 ? -1 : 0);
        assert(!pose_wrap_mdeg(grid+90000*dir-s->target_heading_mdeg));
        if (i==41) {
            assert(s->action==ROUTE_STOP && !s->expected_ports && !s->forbidden_ports);
            assert(total==68364 && total>=68000 && total<=71000 && x==159 && y==-775);
            assert(turns==28 && r.corners==28 && tee==11 && cross==2);
            in.finish_ahead_mm=500.f;
            /* At 5.0 m/s the stop distance exceeds the remaining leg for both passes. */
            assert(center-in.travel_mm==(missed ? 1000 : 1140) && r.phase==FAST_STRAIGHT);
            tick4(&r,&in,in.travel_mm,grid);
            assert(r.phase==FAST_STOP_BRAKE && r.step_idx==42);
            break;
        }
        assert(s->forbidden_ports==(15^topology[i]));
        assert(s->expected_ports==(dir==1 ? 3 : dir==-1 ? 9 : topology[i]));
        if (dir || !missed) {
            int row=missed && i==22 ? 74 : (!dir ? 52 : compact4(i) ? 45 : 40);
            JunctionView j={.detected=1,.cx=46,.cy=row,.confidence=90,.ports=topology[i]};
            int cap=center-vision_ground_range_mm(j.cy);
            tick4(&r,&in,cap,grid);
            for (int k=0;k<2;k++) {
                in.now+=12;
                assert(fast_route_observe(&r,i,++seq,in.now,cap,grid,j)==(k==1));
            }
            assert(r.anchored && r.anchor_odo_mm==center);
        }
        if (!dir) {
            assert(s->action==ROUTE_STRAIGHT);
            if (topology[i]==15) ++cross; else ++tee;
            int pass=center+(missed?200:60);
            tick4(&r,&in,pass-1,grid);
            assert(r.step_idx==i);
            tick4(&r,&in,pass,grid);
            assert(r.step_idx==i+1 && r.corners==turns);
            continue;
        }
        assert(s->action==(dir>0 ? ROUTE_LEFT : ROUTE_RIGHT));
        int trigger=opposite4(i) ? 249 : compact4(i) ? 316 : 368;
        assert(r.last_trigger_mm==trigger && r.closest_row==(missed && i==22 ? 74 : (!dir ? 52 : compact4(i) ? 45 : 40)));
        int start=center-r.last_trigger_mm;
        if (missed && i==22) {
            /* X at +200 mm clearance leaves 234 mm, already inside T15's 316 mm trigger. */
            assert(trigger==316 && center-in.travel_mm==221 && in.travel_mm>start);
            assert(r.phase==FAST_STRAIGHT && r.anchored);
            start=in.travel_mm;
        } else {
            tick4(&r,&in,start-1,grid);
            assert(r.phase==FAST_STRAIGHT);
        }
        tick4(&r,&in,start,grid);
        assert(r.phase==FAST_ARC && r.arc_was_visual && !r.arc_is_u_turn);
        for (int deg=2;deg<=82;deg+=2)
            tick4(&r,&in,start+(int)lroundf((opposite4(i)?165.f:compact4(i)?200.f:235.f)*pose_radians(deg*1000)),grid+dir*deg*1000);
        ++turns;
        assert(r.phase==FAST_EXIT_SETTLE && r.corners==turns && r.step_idx==i+1);
        tick4(&r,&in,r.exit_mm+59,r.grid_heading);
        assert(r.phase==FAST_EXIT_SETTLE);
        tick4(&r,&in,r.exit_mm+60,r.grid_heading);
    }
    in.speed=in.wheel_mps[0]=in.wheel_mps[1]=0.f;
    for (int i=0;i<15;i++) tick4(&r,&in,in.travel_mm,r.grid_heading);
    assert(r.phase==FAST_HOLD);
    in.now+=398;
    tick4(&r,&in,in.travel_mm,r.grid_heading);
    assert(r.phase==FAST_PARKED && r.corners==28 && r.step_idx==42);
}

static void test_finish_drift(void)
{
    FastRoute r;
    FastInput in={.now=100,.dt_ms=2,.speed=4.f,.wheel_mps={4.f,4.f},
                  .line_fresh=true,.line_near_x=46,.line_far_x=46,
                  .finish_ahead_mm=-680.f,.finish_cross_mm=254.f};
    fast_route_init(&r,MYGO_FINAL_28CORNER_PLAN,MYGO_FINAL_28CORNER_STEP_COUNT,0,0,in.now);
    r.step_idx=40;
    r.corners=28;
    r.anchored=true;
    r.anchor_odo_mm=65614;
    tick4(&r,&in,65674,0);
    assert(r.step_idx==41 && r.step_base_odo_mm==65614 && !r.step_base_was_turn);
    tick4(&r,&in,65678,0);
    assert(r.phase==FAST_STRAIGHT && r.step_idx==41);
    in.finish_ahead_mm=0.f; /* A false coordinate match must also be ignored. */
    tick4(&r,&in,65713,0);
    assert(r.phase==FAST_STRAIGHT && r.step_idx==41);
    in.finish_ahead_mm=-680.f;
    tick4(&r,&in,65714,0); /* 65614 + 1200 - 1100 */
    assert(r.phase==FAST_STOP_BRAKE && r.step_idx==42);
    in.speed=in.wheel_mps[0]=in.wheel_mps[1]=0.f;
    for (int i=0;i<15;++i) tick4(&r,&in,66814,0);
    assert(r.phase==FAST_HOLD);
    in.now+=396;
    tick4(&r,&in,66814,0);
    assert(r.phase==FAST_HOLD);
    tick4(&r,&in,66814,0);
    assert(r.phase==FAST_PARKED && r.step_idx==42 && r.corners==28);
    puts("PASS Mode 4 finish: -680 mm drift, brake at 1100 mm, hold 400 ms, parked");
}

static bool observe_center(FastRoute *r, int seq, int ports, int row, int center)
{
    JunctionView j = {.detected=1, .cy=row, .confidence=90, .ports=ports};
    return fast_route_observe(r, r->step_idx, seq, 100u + 15u*seq,
                              center - vision_ground_range_mm(row), r->grid_heading, j);
}

static void test_refine_anchor(void)
{
    RouteStep step = {.action=ROUTE_RIGHT, .expected_ports=9, .dist_mm=800};
    FastRoute r;
    fast_route_init(&r, &step, 1, 0, 0, 100);
    assert(!observe_center(&r, 1, 9, 23, 700) && !r.candidate);
    assert(!observe_center(&r, 2, 9, 28, 700) && r.candidate);
    assert(observe_center(&r, 3, 9, 30, 700) && r.anchor_odo_mm == 700);
    assert(!observe_center(&r, 4, 9, 38, 810) && r.refine_cand && r.anchor_odo_mm == 700);
    FastRoute expired = r;
    assert(!observe_center(&expired, 16, 9, 42, 816) && expired.anchor_odo_mm == 700);
    FastRoute smooth = r;
    assert(!observe_center(&smooth, 5, 9, 37, 710) && !smooth.refine_cand && smooth.anchor_odo_mm == 705);
    FastRoute clipped = r;
    JunctionView j = {.detected=1, .cx=78, .cy=42, .confidence=90, .ports=3};
    assert(!fast_route_observe(&clipped, 0, 5, 175, 816-vision_ground_range_mm(42), clipped.grid_heading, j));
    assert(clipped.anchor_odo_mm == 700 && !clipped.refine_cand);
    assert(!observe_center(&r, 5, 9, 42, 816));
    assert(r.anchor_odo_mm == 813 && r.closest_row == 42 && !r.refine_cand);

    /* Reconfirm a short far-field estimate before row 36. */
    fast_route_init(&r, &step, 1, 0, 0, 100);
    assert(!observe_center(&r, 1, 9, 25, 700) && r.candidate);
    assert(observe_center(&r, 2, 9, 26, 700) && r.anchored);
    assert(r.anchor_odo_mm == 700 && r.closest_row == 26);
    assert(!observe_center(&r, 3, 9, 31, 810) && r.refine_cand && r.anchor_odo_mm == 700);
    assert(!observe_center(&r, 4, 9, 35, 816));
    assert(r.anchor_odo_mm == 813 && r.closest_row == 35 && !r.refine_cand);
}

int main(void)
{
    test_refine_anchor();
    puts("PASS Mode 4 refine: 700 -> 810/816 -> 813 at cy=35");
    assert(MYGO_FAST_SPEED_MM_S==5000 && MYGO_SHORT_TURN_SPEED_MM_S==3300);
    assert(MYGO_ARC_TRIGGER_MM==295 && MYGO_MODEL_LATERAL==61.5f && MYGO_MODEL_RADIUS==.235f);
    assert(MYGO_MODEL_ACCEL==12.0f && MYGO_FAN_PERMILLE==900);
    test_finish_drift();
    test_short_limits();
    test_cruise_sight();
    test_crossing_brake_preview();
    test_final(false);
    test_final(true);
    puts("PASS Mode 4: 68364 mm, 28 turns, 11 tees, 2 crosses, S stop, visual/odo passes, short <=800");
    return 0;
}
#elif MYGO_FAST_PLAN_MODE == 3
/* Synthetic observations and encoder poses drive the production state machine.
 * Check both edges of all nine junction windows independently of the drive. */
static FastTarget survey_tick(FastRoute *r, FastInput *in, int travel, int heading)
{
    assert(travel >= in->travel_mm);
    in->now += 2u + (uint32_t)((travel-in->travel_mm)/3);
    in->travel_mm = travel;
    in->heading_mdeg = heading;
    FastTarget target = fast_route_tick(r,in);
    assert(!target.fault && !r->fault_code && !r->fault_stopping);
    return target;
}

static void test_windows(void)
{
    const int early[]={180,180,180,180,205,296,180,180,198};
    const int late[] ={320,320,320,320,320,444,320,320,320};
    for (int i=0;i<9;++i) {
        const RouteStep *s=&MYGO_SURVEY_6CORNER_PLAN[i];
        const int offsets[]={-early[i]-1,-early[i],late[i],late[i]+1};
        for (int k=0;k<4;++k) {
            FastRoute r;
            fast_route_init(&r,MYGO_SURVEY_6CORNER_PLAN,MYGO_SURVEY_6CORNER_STEP_COUNT,0,0,100);
            r.step_idx=i;
            r.step_base_odo_mm=1000;
            JunctionView j={.detected=1,.cy=40,.cx=46,.confidence=90,.ports=s->expected_ports};
            int center=1000+s->dist_mm+offsets[k];
            int cap=center-vision_ground_range_mm(j.cy);
            bool inside=k==1 || k==2;
            assert(!fast_route_observe(&r,i,1,104,cap,0,j) && r.candidate==inside);
            assert(fast_route_observe(&r,i,2,110,cap,0,j)==inside);
            assert(r.anchored==inside && (!inside || r.anchor_odo_mm==center));
        }
    }
}

static void test_survey(int missed_mask, bool use_distance_stop)
{
    const int lengths[] = {820,840,430,750,1025,1480,890,835,990,2790};
    const int ports[] = {9,9,13,3,9,13,9,13,9,0};
    const int forbid[] = {2,4,2,4,4,2,4,2,4,0};
    const int dirs[] = {-1,-1,0,1,-1,0,-1,0,-1,0};
    FastInput in = {.now=100,.dt_ms=2,.speed=3.f,.wheel_mps={3.f,3.f},
                    .finish_ahead_mm=3000.f,.line_fresh=true,.line_near_x=46,.line_far_x=46};
    FastRoute r;
    fast_route_init(&r,MYGO_SURVEY_6CORNER_PLAN,MYGO_SURVEY_6CORNER_STEP_COUNT,0,0,in.now);
    unsigned seq=0;
    assert(r.count==10 && fabsf(car_model.radius-.230f)<.0001f);
    assert(MYGO_FAST_SPEED_MM_S==3000 && MYGO_SHORT_TURN_SPEED_MM_S==2200);
    assert(MYGO_ARC_TRIGGER_MM==270 && MYGO_MODEL_LATERAL==28.f);
    for (int i=0;i<10;++i) {
        const RouteStep *s=&r.steps[i];
        assert(r.phase==(i==2 ? FAST_EXIT_SETTLE : FAST_STRAIGHT) && r.step_idx==i && !r.anchored);
        assert(s->expected_ports==ports[i] && s->forbidden_ports==forbid[i]);
        assert(s->dist_mm==lengths[i]);
        int center=r.step_base_odo_mm+lengths[i], grid=r.grid_heading;
        if (i==9) {
            assert(s->action==ROUTE_STOP && r.corners==6 && grid==-360000);
            /* At 3.0 m/s, brake at 637.5 mm (638 mm rounded). Test the two stop paths separately. */
            int stop=center-(use_distance_stop ? 638 : 740);
            in.finish_ahead_mm=use_distance_stop ? 800.f : 638.f;
            survey_tick(&r,&in,stop-1,grid);
            assert(r.phase==FAST_STRAIGHT && r.step_idx==9);
            if (!use_distance_stop) in.finish_ahead_mm=637.5f;
            survey_tick(&r,&in,stop,grid);
            assert(r.phase==FAST_STOP_BRAKE && r.step_idx==10);
            break;
        }
        if (!dirs[i]) {
            int corners=i==2 ? 2 : i==5 ? 4 : 5;
            bool missed_tee=(missed_mask & (i==2 ? 1 : i==5 ? 2 : 4))!=0;
            assert(s->action==ROUTE_STRAIGHT && r.corners==corners);
            /* A temporarily missing UP arm must not start a right turn. */
            JunctionView partial={.detected=1,.cy=70,.cx=46,.confidence=90,.ports=9};
            for (int k=0;k<2;++k) {
                in.now+=12;
                assert(!fast_route_observe(&r,i,++seq,in.now,center-vision_ground_range_mm(70),grid,partial));
            }
            /* The 430 mm tee reaches the near band during the 90 mm exit settle. */
            if (i==2) {
                survey_tick(&r,&in,r.exit_mm+30,grid);
                assert(r.phase==FAST_EXIT_SETTLE && !r.anchored);
                if (!missed_tee) {
                    JunctionView tee={.detected=1,.cy=84,.confidence=90,.ports=13};
                    assert(fast_route_observe(&r,i,++seq,in.now,center-vision_ground_range_mm(tee.cy),grid,tee));
                    assert(r.anchored && r.anchor_odo_mm==center);
                }
                /* With the 299 mm trigger the -121 mm sample is still in settle. */
                survey_tick(&r,&in,center-121,grid);
                assert(r.phase==FAST_EXIT_SETTLE && r.step_idx==i && r.anchored==!missed_tee);
                survey_tick(&r,&in,r.exit_mm+90,grid);
            } else survey_tick(&r,&in,center-230,grid);
            assert(r.phase==FAST_STRAIGHT && r.anchored==(i==2 && !missed_tee) && r.step_idx==i);
            if (!missed_tee && i!=2) {
                JunctionView j={.detected=1,.cy=98,.confidence=90,.ports=13};
                /* The near tee can still be visible just after settling. */
                for (int k=0;k<2;++k) {
                    in.now+=6;
                    assert(fast_route_observe(&r,i,++seq,in.now,center-vision_ground_range_mm(j.cy),grid,j)==(k==1));
                }
            }
            survey_tick(&r,&in,center-(i==2 ? 115 : 121),grid);
            assert(r.phase==FAST_STRAIGHT && r.step_idx==i);
            int advance=center+(missed_tee ? 200 : 60);
            survey_tick(&r,&in,advance-1,grid);
            assert(r.step_idx==i && r.anchored==!missed_tee);
            survey_tick(&r,&in,advance,grid);
            assert(r.step_idx==i+1 && r.step_base_odo_mm==center && r.corners==corners);
            for (int k=0;k<2;++k) {
                in.now+=12;
                assert(!fast_route_observe(&r,i+1,++seq,in.now,center-vision_ground_range_mm(70),grid,partial));
            }
            assert(!r.anchored && !r.candidate && r.phase==FAST_STRAIGHT);
            continue;
        }
        assert(s->action==(dirs[i]>0 ? ROUTE_LEFT : ROUTE_RIGHT));
        int mask=ports[i];
        if ((i==1 || i==6 || i==8) && missed_mask) mask|=PORT_LEFT;
        JunctionView j={.detected=1,.cy=40,.confidence=90,.ports=mask,.cx=46};
        int cap=center-vision_ground_range_mm(j.cy);
        survey_tick(&r,&in,cap,grid);
        j.ports=mask|forbid[i];
        assert(!fast_route_observe(&r,i,++seq,in.now,cap,grid,j) && !r.candidate);
        j.ports=mask;
        in.now+=6;
        assert(!fast_route_observe(&r,i,++seq,in.now,cap,grid,j) && r.candidate);
        in.now+=6;
        assert(fast_route_observe(&r,i,++seq,in.now,cap,grid,j) && r.anchored);
        j.cy=50;
        in.now+=12;
        assert(!fast_route_observe(&r,i,++seq,in.now,center-vision_ground_range_mm(j.cy),grid,j));
        assert(r.closest_row==50 && r.last_trigger_mm==299);
        int start=center-r.last_trigger_mm;
        survey_tick(&r,&in,start-1,grid);
        assert(r.phase==FAST_STRAIGHT);
        FastTarget target=survey_tick(&r,&in,start,grid);
        assert(r.phase==FAST_ARC && r.arc_was_visual && r.direction==dirs[i] && !r.arc_is_u_turn);
        float limit=sqrtf(MYGO_MODEL_LATERAL*.230f);
        assert(fabsf(target.speed-limit)<.001f);
        assert(r.last_trigger_mm==299);
        for (int deg=5;deg<=85;deg+=5)
            survey_tick(&r,&in,start+(int)lroundf(230.f*pose_radians(deg*1000)),grid+dirs[i]*deg*1000);
        assert(r.phase==FAST_EXIT_SETTLE && r.step_idx==i+1);
        assert(r.grid_heading==grid+dirs[i]*90000 && pose_wrap_mdeg(r.grid_heading-s->target_heading_mdeg)==0);
        if (i!=1) survey_tick(&r,&in,r.exit_mm+90,r.grid_heading);
    }
    in.speed=in.wheel_mps[0]=in.wheel_mps[1]=0.f;
    for (int i=0;i<15;++i) survey_tick(&r,&in,in.travel_mm,r.grid_heading);
    assert(r.phase==FAST_HOLD);
    in.now+=396;
    survey_tick(&r,&in,in.travel_mm,r.grid_heading);
    assert(r.phase==FAST_HOLD);
    survey_tick(&r,&in,in.travel_mm,r.grid_heading);
    assert(r.phase==FAST_PARKED && !r.fault_stopping && r.corners==6 && r.step_idx==10);
}

int main(void)
{
    test_windows();
    for (int k=0;k<16;++k) test_survey(k&7,k&8);
    puts("PASS survey: 10 steps 5R/1L, 3 tees (8 masks), 9 windows, R230, 3.0 m/s, 299 mm, position or 2790 mm stop, 400 ms hold");
    return 0;
}
#else
static bool observe_center(FastRoute *r, int seq, int ports, int row, int center)
{
    JunctionView j = {.detected=1, .cy=row, .confidence=90, .ports=ports};
    return fast_route_observe(r, r->step_idx, seq, 100u + 15u*seq,
                              center - vision_ground_range_mm(row), r->grid_heading, j);
}

static void test_observation_heading(void)
{
    const RouteStep right = {.action=ROUTE_RIGHT, .expected_ports=PORT_DOWN | PORT_RIGHT, .dist_mm=880};
    FastRoute r;
    fast_route_init(&r, &right, 1, 0, 90000, 100);
    JunctionView j = {.detected=1, .cx=72, .cy=60, .confidence=85, .ports=PORT_DOWN | PORT_RIGHT};
    int cap = 880 - vision_ground_range_mm(j.cy);
    assert(!fast_route_observe(&r, 0, 1, 115, cap, r.grid_heading-35000, j) && !r.candidate);
    j.ports = PORT_DOWN | PORT_LEFT;
    assert(!fast_route_observe(&r, 0, 2, 130, cap, r.grid_heading-18000, j) && !r.candidate);
    assert(!fast_route_observe(&r, 0, 3, 145, cap, r.grid_heading-7000, j) && r.candidate);
    assert(fast_route_observe(&r, 0, 4, 160, cap, r.grid_heading-7000, j) && r.anchored);

    FastInput in = {.now=162, .dt_ms=2, .travel_mm=880, .speed=2.f,
                    .heading_mdeg=r.grid_heading-38000, .wheel_mps={2.f,2.f}};
    /* Stay on the approach for 38 ms, then hit 40 ms at the turn trigger. */
    in.travel_mm = 100;
    for (int ms = 2; ms < 40; ms += 2) {
        in.now = 160u + (uint32_t)ms;
        fast_route_tick(&r, &in);
        assert(r.phase == FAST_STRAIGHT && r.head_err_ms == ms && !r.fault_stopping);
    }
    in.travel_mm = 880;
    in.now = 200;
    FastTarget out = fast_route_tick(&r, &in);
    assert(r.phase == FAST_STOP_BRAKE && r.fault_stopping && r.fault_code == WRONG_WAY);
    assert(out.speed == 0.f && out.yaw == 0.f);
}

static void test_distance_windows(void)
{
    const RouteStep steps[] = {{.action=ROUTE_STRAIGHT, .expected_ports=7, .dist_mm=640},
                               {.action=ROUTE_LEFT, .expected_ports=3, .forbidden_ports=PORT_UP, .dist_mm=1225}};
    FastRoute r;
    fast_route_init(&r, steps, 2, 0, 0, 100);
    assert(r.step_base_odo_mm == 0 && !r.step_base_was_turn && r.last_trigger_mm == MYGO_ARC_TRIGGER_MM);
    FastInput in = {.now=110, .speed=1.5f};
    fast_route_tick(&r, &in);
    r.corners = 1;
    r.step_base_odo_mm = r.prev_anchor_mm = 1500;
    r.step_base_was_turn = true;
    int center = 1500 + 640 - (int)lroundf(.43f * r.last_trigger_mm);

    FastRoute settle = r;
    settle.phase = FAST_EXIT_SETTLE;
    assert(observe_center(&settle, 1, 7, 46, center+25));
    settle.phase = FAST_STRAIGHT;
    in.travel_mm = center+25+60;
    fast_route_tick(&settle, &in);
    assert(settle.step_idx == 1 && settle.step_base_odo_mm == center+25 && !settle.step_base_was_turn);
    assert(settle.suppress_until_mm == center+25+240);

    assert(!observe_center(&r, 1, 3, 26, center));
    assert(!observe_center(&r, 2, 3, 31, center));
    assert(!observe_center(&r, 3, 3, 38, center) && r.step_idx == 0 && !r.anchored);
    in.travel_mm = center+199;
    fast_route_tick(&r, &in); assert(r.step_idx == 0);
    ++in.travel_mm;
    fast_route_tick(&r, &in);
    assert(r.step_idx == 1 && r.step_base_odo_mm == center && !r.step_base_was_turn);
    assert(!r.anchored && r.suppress_until_mm == center+180);
    assert(!observe_center(&r, 4, 3, 50, center+200));
    assert(!observe_center(&r, 5, 3, 51, center+200) && !r.candidate);

    int next = center + 1225;
    for (int sign=-1; sign<=1; sign+=2) {
        int tol = (int)lroundf(1225 * (sign < 0 ? .20f : .30f));
        FastRoute edge = r;
        int outside = next + sign*(tol+1);
        assert(!observe_center(&edge, 6, 3, 44, outside));
        assert(!observe_center(&edge, 7, 3, 46, outside) && !edge.candidate);
        int offsets[] = {sign < 0 ? 120 : 250, tol};
        for (int i=0; i<2; ++i) {
            FastRoute inside = r;
            int target = next + sign*offsets[i];
            assert(!observe_center(&inside, 6, 3, 44, target));
            assert(observe_center(&inside, 7, 3, 46, target) && inside.anchor_odo_mm == target);
        }
    }
    /* Fallback is gated by grid alignment even after crossing the estimate. */
    in.travel_mm = next+300;
    in.heading_mdeg = 12001;
    fast_route_tick(&r, &in); assert(r.phase == FAST_STRAIGHT && !r.anchored);
    in.heading_mdeg = 0;
    fast_route_tick(&r, &in);
    assert(r.phase == FAST_ARC && !r.arc_was_visual && r.anchor_odo_mm == next);
    RouteStep no_distance = {.action=ROUTE_STRAIGHT, .expected_ports=7};
    fast_route_init(&r, &no_distance, 1, 0, 0, 100);
    fast_route_tick(&r, &in); assert(r.phase == FAST_STRAIGHT && r.step_idx == 0);
}

static void test_asymmetric_window(void)
{
    const RouteStep turn = {.action=ROUTE_LEFT, .expected_ports=3, .dist_mm=800};
    const int offsets[] = {-260, -181, -180, -120, 250, 320, 321};
    for (size_t i=0; i<sizeof offsets/sizeof offsets[0]; ++i) {
        FastRoute r;
        fast_route_init(&r, &turn, 1, 0, 0, 100);
        int center = turn.dist_mm + offsets[i];
        bool accepted = offsets[i] >= -180 && offsets[i] <= 320;
        assert(!observe_center(&r, 1, 3, 44, center) && r.candidate == accepted);
        assert(observe_center(&r, 2, 3, 46, center) == accepted);
        assert(r.anchor_odo_mm == (accepted ? center : -1));
    }
}

static void test_far_rows(void)
{
    const struct { int row, confidence; bool accepted; } cases[] = {
        {23,90,false}, {24,75,false}, {24,80,true}, {27,79,false}, {27,80,true}, {28,75,true}
    };
    for (size_t i=0; i<sizeof cases/sizeof cases[0]; ++i) {
        FastRoute r;
        fast_route_init(&r, MYGO_OUTER_CCW_PLAN, 5, 0, 0, 100);
        JunctionView j = {.detected=1, .ports=PORT_DOWN | PORT_LEFT,
                          .cy=cases[i].row, .confidence=cases[i].confidence};
        int cap = MYGO_OUTER_CCW_PLAN[0].dist_mm - vision_ground_range_mm(j.cy);
        assert(!fast_route_observe(&r, 0, 1, 115, cap, 0, j));
        assert(r.candidate == cases[i].accepted);
        assert(fast_route_observe(&r, 0, 2, 130, cap, 0, j) == cases[i].accepted);
    }
}

static void test_outer_plans(void)
{
    const int calibrated[2][5] = {{1740,1940,4545,1920,2760}, {2770,1900,4550,1900,1740}};
    const RouteStep *plans[] = {MYGO_OUTER_CCW_PLAN, MYGO_OUTER_CW_PLAN};
    for (int i=0; i<2; ++i) {
        const RouteStep *plan = plans[i];
        for (int k=0; k<5; ++k) assert(plan[k].dist_mm == calibrated[i][k]);
        assert(plan[4].action == ROUTE_STOP);
        for (int k=0; k<4; ++k) {
            assert(plan[k].action == (i == 0 ? ROUTE_LEFT : ROUTE_RIGHT));
            assert(plan[k].forbidden_ports & PORT_UP);
            assert(plan[k].expected_ports == (PORT_DOWN | (i == 0 ? PORT_LEFT : PORT_RIGHT)));
        }
    }
}

static void test_unanchored_braking(void)
{
    FastRoute r;
    fast_route_init(&r, &MYGO_OUTER_CCW_PLAN[1], 1, 0, 0, 100);
    FastInput in = {.now=120, .speed=.001f*MYGO_FAST_SPEED_MM_S,
                    .line_fresh=true, .line_near_x=46, .line_far_x=46};
    float cruise = fast_route_tick(&r, &in).speed;
    float arc = fminf(cruise, sqrtf(vm_lateral_limit() * car_model.radius));
    in.travel_mm = r.steps[0].dist_mm - r.last_trigger_mm - 71;
    in.now += 2;
    FastTarget out = fast_route_tick(&r, &in);
    assert(!r.anchored && r.phase == FAST_STRAIGHT && !out.fault);
    if (cruise > arc + .02f)
        assert(out.speed < cruise && out.speed >= arc);
    else
        assert(out.speed == cruise);

    /* At 2 m/s, lag consumes 96 mm, so the old 60 mm margin leaves 24 mm. */
    fast_route_init(&r, MYGO_OUTER_CCW_PLAN, 5, 0, 0, 100);
    in = (FastInput){.now=120, .speed=2.f, .line_fresh=true, .line_near_x=46, .line_far_x=46};
    cruise = fast_route_tick(&r, &in).speed;
    arc = sqrtf(vm_lateral_limit() * car_model.radius);
    in.travel_mm = 1740 - r.last_trigger_mm - 180;
    in.now += 2;
    out = fast_route_tick(&r, &in);
    assert(r.steps[0].dist_mm == 1740 && arc < cruise - .02f && !r.anchored &&
           r.phase == FAST_STRAIGHT && !out.fault && fabsf(out.speed - arc) < .001f);
}

static void test_clipped_ports(void)
{
    const RouteStep right = {.action=ROUTE_RIGHT, .expected_ports=PORT_DOWN | PORT_RIGHT,
                             .forbidden_ports=PORT_UP, .dist_mm=1000};
    const JunctionView clipped = {.detected=1, .cx=62, .cy=66, .ports=3, .confidence=90};
    const int capture = 1000 - vision_ground_range_mm(clipped.cy);
    FastRoute r;
    const enum FastPhase phases[] = {FAST_STRAIGHT, FAST_EXIT_SETTLE};
    for (size_t i=0; i<sizeof phases/sizeof phases[0]; ++i) {
        fast_route_init(&r, &right, 1, 0, 0, 100);
        r.phase = phases[i];
        assert(!fast_route_observe(&r, 0, 1, 115, capture, r.grid_heading, clipped) && r.candidate && !r.anchored);
        assert(fast_route_observe(&r, 0, 2, 130, capture+4, r.grid_heading, clipped) && r.anchor_odo_mm == 1002);
    }

    /* Exercise the edge fallback independently of the route table's forbidden mask. */
    const RouteStep right880 = {.action=ROUTE_RIGHT, .expected_ports=PORT_DOWN | PORT_RIGHT,
                                .dist_mm=880};
    JunctionView edge = {.detected=1, .cx=76, .cy=60, .confidence=85,
                         .ports=PORT_DOWN | PORT_LEFT | PORT_UP};
    int cap880 = 880 - vision_ground_range_mm(edge.cy);
    fast_route_init(&r, &right880, 1, 0, 0, 100);
    assert(!fast_route_observe(&r, 0, 1, 115, cap880, r.grid_heading, edge) && !r.candidate && !r.anchored);
    edge.ports = PORT_DOWN | PORT_LEFT;
    assert(!fast_route_observe(&r, 0, 2, 130, cap880, r.grid_heading, edge) && r.candidate && !r.anchored);
    assert(fast_route_observe(&r, 0, 3, 145, cap880, r.grid_heading, edge) && r.anchored);

    const struct { int cx, confidence, ports, center, dist; } rejected[] = {
        {78,90,3,1321,1000}, {78,90,3,679,1000},
        {78,75,3,1000,1000}, {78,90,7,1000,1000}, {78,90,3,1000,0},
        {78,90,PORT_DOWN,1000,1000}, {78,90,PORT_LEFT,1000,1000}
    };
    for (size_t i=0; i<sizeof rejected/sizeof rejected[0]; ++i) {
        RouteStep s = right;
        s.dist_mm = rejected[i].dist;
        JunctionView j = clipped;
        j.cx = rejected[i].cx;
        j.confidence = rejected[i].confidence;
        j.ports = rejected[i].ports;
        fast_route_init(&r, &s, 1, 0, 0, 100);
        int cap = rejected[i].center - vision_ground_range_mm(j.cy);
        assert(!fast_route_observe(&r, 0, 1, 115, cap, r.grid_heading, j));
        assert(!fast_route_observe(&r, 0, 2, 130, cap, r.grid_heading, j) && !r.candidate && !r.anchored);
    }
    fast_route_init(&r,&right,1,0,0,100);
    assert(!observe_center(&r,1,9,43,1000) && r.candidate);
    JunctionView middle = {.detected=1,.cx=50,.cy=58,.ports=3,.confidence=90};
    FastRoute pending=r;
    assert(fast_route_observe(&r,0,2,130,1000-vision_ground_range_mm(58),r.grid_heading,middle) && r.anchored);
    for (int i=0; i<3; ++i) {
        r=pending;
        middle.cy=i==0 ? 38 : 58;
        middle.ports=i==1 ? 7 : 3;
        assert(!fast_route_observe(&r,0,2,130,(i==2 ? 1400 : 1000)-vision_ground_range_mm(middle.cy),r.grid_heading,middle));
        assert(!r.anchored);
    }
    RouteStep left = {.action=ROUTE_LEFT, .expected_ports=PORT_DOWN | PORT_LEFT, .dist_mm=1000};
    JunctionView j = clipped;
    j.cx=35; j.ports=PORT_DOWN | PORT_RIGHT; j.confidence=80;
    fast_route_init(&r, &left, 1, 0, 0, 100);
    assert(!fast_route_observe(&r, 0, 1, 115, capture, r.grid_heading, j));
    assert(fast_route_observe(&r, 0, 2, 130, capture, r.grid_heading, j));
}

static void test_arc_prelook(void)
{
    RouteStep steps[] = {
        {.action=ROUTE_LEFT, .expected_ports=3},
        {.action=ROUTE_RIGHT, .expected_ports=9, .forbidden_ports=PORT_UP, .dist_mm=476}
    };
    FastRoute r;
    fast_route_init(&r, steps, 2, 0, 0, 100);
    assert(!r.next_candidate && !r.next_anchored && r.next_anchor_mm == -1);
    assert(!observe_center(&r, 1, 3, 50, 1000));
    assert(observe_center(&r, 2, 3, 54, 1000));
    FastInput in = {.now=140, .travel_mm=900, .speed=1.5f};
    fast_route_tick(&r, &in);
    assert(r.phase == FAST_ARC && r.arc_was_visual && r.prev_dir == 1);
    int center = 1476 - (int)lroundf(.43f * r.last_trigger_mm);
    in.now=145; in.heading_mdeg=61999;
    fast_route_tick(&r, &in);
    assert(!observe_center(&r, 3, 9, 54, center) && !r.next_anchored && r.sequence == 2);
    in.now=146; in.heading_mdeg=62000;
    fast_route_tick(&r, &in);
    assert(r.arc_prelook);
    FastRoute capped = r;
    capped.step_limit = 1;
    assert(!observe_center(&capped, 3, 9, 54, center) && capped.sequence == 2);
    JunctionView clipped = {.detected=1, .cy=54, .cx=78, .ports=3, .confidence=90};
    int cap = center - vision_ground_range_mm(54);
    assert(!fast_route_observe(&r, 1, 3, 148, cap, r.grid_heading, clipped) && r.sequence == 2);
    assert(!fast_route_observe(&r, 0, 3, 149, cap, r.grid_heading, clipped) && !r.next_candidate && !r.next_anchored);
    assert(!observe_center(&r, 3, 9, 54, center) && !r.next_anchored);
    assert(!observe_center(&r, 4, 9, 54, 1239) && !r.next_anchored);
    assert(!observe_center(&r, 5, 9, 54, center+321) && !r.next_anchored);
    FastRoute probe = r;
    steps[1].dist_mm = 610;
    assert(!observe_center(&probe,6,9,42,center+134) && probe.next_candidate && !probe.next_anchored);
    probe = r;
    steps[1].dist_mm = 800;
    assert(!observe_center(&probe, 6, 9, 70, center+324) && !probe.next_anchored);
    assert(!observe_center(&probe, 7, 9, 72, center+324) && !probe.next_candidate && !probe.next_anchored);
    steps[1].action = ROUTE_STRAIGHT;
    assert(!observe_center(&probe, 8, 9, 31, center+324) && !probe.next_anchored);
    assert(!observe_center(&probe, 9, 9, 36, center+324) && probe.next_anchored);
    steps[1].action = ROUTE_RIGHT;
    steps[1].dist_mm = 476;
    probe = r;
    assert(!observe_center(&probe, 6, 9, 38, center) && !probe.next_anchored && !probe.next_candidate);
    JunctionView near = {.detected=1, .cy=44, .confidence=79, .ports=9};
    cap = center - vision_ground_range_mm(44);
    assert(!fast_route_observe(&probe, 0, 7, 200, cap, probe.grid_heading, near) && !probe.next_anchored);
    near.confidence=85;
    assert(!fast_route_observe(&probe, 0, 8, 215, cap, probe.grid_heading, near) && probe.next_candidate && !probe.next_anchored);
    assert(!fast_route_observe(&probe, 0, 9, 230, cap, probe.grid_heading, near) && probe.next_anchored);
    assert(probe.next_anchor_mm == center && probe.next_closest_row == 44);
    FastRoute handover=r;
    assert(!observe_center(&handover,6,9,46,center) && handover.next_candidate && !handover.next_anchored);
    FastInput exit=in; exit.now=200; exit.heading_mdeg=82000;
    fast_route_tick(&handover,&exit);
    assert(handover.phase==FAST_EXIT_SETTLE && handover.candidate && !handover.anchored);
    JunctionView second={.detected=1,.cy=47,.confidence=90,.ports=9};
    assert(fast_route_observe(&handover,handover.arc_step_idx,7,205,center-vision_ground_range_mm(47),handover.grid_heading,second));
    assert(!observe_center(&r, 6, 9, 58, center) && r.next_anchored && r.next_anchor_mm == center);
    assert(!observe_center(&r, 7, 9, 70, center+8) && r.next_anchor_mm == center+4);
    assert(r.anchor_odo_mm == 1000 && r.step_idx == 0);
    in.now=208; in.heading_mdeg=82000;
    fast_route_tick(&r, &in);
    assert(r.phase == FAST_EXIT_SETTLE && r.step_idx == 1 && r.step_base_visual && r.anchored);
    assert(r.anchor_odo_mm == center+4 && r.closest_row == 70 && !r.arc_prelook && r.next_anchor_mm == -1);
}

static void test_outer_corner_ports(void)
{
    const int outer_steps[] = {0, 2, 12, 17, 20, 21, 22};
    for (size_t i = 0; i < sizeof outer_steps / sizeof outer_steps[0]; ++i)
        assert(MYGO_NUMBERED_PHOTO_PLAN[outer_steps[i]].forbidden_ports & PORT_UP);

    const int printed_junctions[] = {12, 21};
    for (size_t i = 0; i < sizeof printed_junctions / sizeof printed_junctions[0]; ++i) {
        const RouteStep *s = &MYGO_NUMBERED_PHOTO_PLAN[printed_junctions[i]];
        FastRoute r;
        fast_route_init(&r, s, 1, 0, 0, 100);
        int tee = PORT_DOWN | PORT_LEFT | PORT_UP;
        assert(!observe_center(&r, 1, tee, 60, s->dist_mm));
        assert(!observe_center(&r, 2, tee, 62, s->dist_mm) && !r.candidate && !r.anchored);
        assert(!observe_center(&r, 3, PORT_DOWN | PORT_LEFT, 64, s->dist_mm));
        assert(observe_center(&r, 4, PORT_DOWN | PORT_LEFT, 66, s->dist_mm));
    }
}

static void test_short_turn_bridge(void)
{
    RouteStep steps[] = {
        {.action=ROUTE_LEFT, .dist_mm=476}, {.action=ROUTE_RIGHT, .dist_mm=476},
        {.action=ROUTE_LEFT, .dist_mm=476}
    };
    FastRoute base;
    fast_route_init(&base, steps, 3, 0, 0, 100);
    FastInput in = {.now=120, .speed=1.5f};
    fast_route_tick(&base, &in);
    base.step_base_visual = true;
    base.arc_exit_step_idx = base.step_idx;
    base.step_base_odo_mm = base.prev_anchor_mm = 1000;
    int center = 1476;
    int start = center - base.last_trigger_mm;
    base.prev_dir = -1;
    const enum FastPhase phases[] = {FAST_EXIT_SETTLE, FAST_STRAIGHT};
    for (size_t i=0; i<sizeof phases/sizeof phases[0]; ++i) {
        FastRoute r = base;
        r.phase = phases[i];
        r.exit_mm = start - (r.phase == FAST_STRAIGHT ? 30 : 25);
        int heading_limit = r.phase == FAST_STRAIGHT ? 15000 : 12000;
        in.line_fresh=false;
        in.heading_mdeg=0; in.travel_mm=start-1;
        fast_route_tick(&r, &in); assert(r.phase == phases[i]);
        ++in.travel_mm; ++r.exit_mm;
        fast_route_tick(&r, &in); assert(r.phase == phases[i]);
        --r.exit_mm;
        in.heading_mdeg=-heading_limit-1;
        fast_route_tick(&r, &in); assert(r.phase == phases[i]);
        in.heading_mdeg=-heading_limit;
        FastTarget out = fast_route_tick(&r, &in);
        assert(r.phase == FAST_ARC && r.anchored && r.anchor_odo_mm == center);
        assert(!r.arc_was_visual && out.speed > 0.f && out.yaw == 0.f);
        in.heading_mdeg=82000;
        fast_route_tick(&r, &in);
        assert(r.phase == FAST_EXIT_SETTLE && r.step_idx == 1 && !r.step_base_visual);
        assert(r.bridge_chain == 1);
        in.heading_mdeg=90000; in.travel_mm+=400;
        fast_route_tick(&r, &in);
        assert(r.phase == FAST_STRAIGHT && r.bridge_chain == 1 && !r.anchored);
        in.line_fresh=true;
        fast_route_tick(&r, &in);
        assert(r.phase==FAST_ARC && r.bridge_chain==2 && !r.arc_was_visual);
        in.heading_mdeg=8000;
        fast_route_tick(&r, &in);
        assert(r.phase==FAST_EXIT_SETTLE && r.step_idx==2);
        in.heading_mdeg=0; in.travel_mm+=400;
        fast_route_tick(&r, &in); fast_route_tick(&r, &in);
        assert(r.phase==FAST_STRAIGHT && !r.anchored && r.bridge_chain==2);
        assert(!observe_center(&r,10,3,50,r.step_base_odo_mm+476));
        assert(observe_center(&r,11,3,51,r.step_base_odo_mm+476) && r.bridge_chain==0);
    }
    const int lengths[] = {689, 0};
    in.heading_mdeg=0; in.travel_mm=2000;
    for (size_t i=0; i<sizeof lengths/sizeof lengths[0]; ++i) {
        FastRoute r = base;
        steps[0].dist_mm = lengths[i];
        fast_route_tick(&r, &in);
        assert(r.phase == FAST_STRAIGHT && !r.anchored);
    }
}

static void test_settle_confirmation_and_overrun(void)
{
    RouteStep turn = {.action=ROUTE_LEFT, .expected_ports=3, .dist_mm=800};
    FastRoute r;
    fast_route_init(&r,&turn,1,0,0,0);
    r.phase=FAST_EXIT_SETTLE;
    assert(!observe_center(&r,1,3,56,800) && !r.anchored && r.candidate);
    assert(observe_center(&r,2,3,56,800) && r.anchored);
    turn.dist_mm=476;
    fast_route_init(&r,&turn,1,0,0,0);
    r.phase=FAST_EXIT_SETTLE;
    assert(observe_center(&r,1,3,50,476) && r.anchored);
    turn.dist_mm=800;
    fast_route_init(&r,&turn,1,0,0,0);
    FastInput in={.now=100, .travel_mm=800+320+180, .speed=2.f, .dt_ms=2};
    fast_route_tick(&r,&in);
    assert(r.phase==FAST_STRAIGHT);
    ++in.travel_mm;
    fast_route_tick(&r,&in);
    assert(r.phase==FAST_STOP_BRAKE && r.fault_stopping && r.fault_code==DISTANCE);
}

static void test_refine_anchor(void)
{
    RouteStep step = {.action=ROUTE_RIGHT, .expected_ports=9, .dist_mm=800};
    FastRoute r;
    fast_route_init(&r, &step, 1, 0, 0, 100);
    assert(!observe_center(&r, 1, 9, 23, 700) && !r.candidate);
    assert(!observe_center(&r, 2, 9, 28, 700) && r.candidate);
    assert(observe_center(&r, 3, 9, 30, 700) && r.anchor_odo_mm == 700);
    assert(!observe_center(&r, 4, 9, 38, 810) && r.refine_cand && r.anchor_odo_mm == 700);
    FastRoute expired = r;
    assert(!observe_center(&expired, 16, 9, 42, 816) && expired.anchor_odo_mm == 700);
    FastRoute smooth = r;
    assert(!observe_center(&smooth, 5, 9, 37, 710) && !smooth.refine_cand && smooth.anchor_odo_mm == 705);
    FastRoute clipped = r;
    JunctionView j = {.detected=1, .cx=78, .cy=42, .confidence=90, .ports=3};
    assert(!fast_route_observe(&clipped, 0, 5, 175, 816-vision_ground_range_mm(42), clipped.grid_heading, j));
    assert(clipped.anchor_odo_mm == 700 && !clipped.refine_cand);
    assert(!observe_center(&r, 5, 9, 42, 816));
    assert(r.anchor_odo_mm == 813 && r.closest_row == 42 && !r.refine_cand);

    /* Reconfirm a short far-field estimate before row 36. */
    fast_route_init(&r, &step, 1, 0, 0, 100);
    assert(!observe_center(&r, 1, 9, 25, 700) && r.candidate);
    assert(observe_center(&r, 2, 9, 26, 700) && r.anchored);
    assert(r.anchor_odo_mm == 700 && r.closest_row == 26);
    assert(!observe_center(&r, 3, 9, 31, 810) && r.refine_cand && r.anchor_odo_mm == 700);
    assert(!observe_center(&r, 4, 9, 35, 816));
    assert(r.anchor_odo_mm == 813 && r.closest_row == 35 && !r.refine_cand);
}

static void test_settle_direction(void)
{
    RouteStep step = {.action=ROUTE_RIGHT, .dist_mm=476};
    for (int prior=-1; prior<=1; prior+=2) {
        for (int visual=0; visual<=1; ++visual) {
            FastRoute r;
            fast_route_init(&r, &step, 1, 0, 90000, 100);
            r.phase=FAST_EXIT_SETTLE;
            r.exit_mm=1000;
            r.prev_dir=prior;
            r.step_base_odo_mm=750;
            r.step_base_visual=true;
            r.arc_exit_step_idx=r.step_idx;
            r.anchored=visual != 0;
            if (visual) r.anchor_odo_mm=1100;
            FastInput in={.now=120, .speed=1.5f, .heading_mdeg=82000};
            in.travel_mm=r.exit_mm+(prior==-1 ? 0 : 25)-1;
            fast_route_tick(&r,&in);
            assert(r.phase==FAST_EXIT_SETTLE);
            ++in.travel_mm;
            in.yaw_cdps=prior*35000;
            if (prior==1) {
                ++in.travel_mm; /* 26 mm into settle, still rotating left. */
                fast_route_tick(&r,&in);
                assert(r.phase==FAST_EXIT_SETTLE);
                FastRoute late=r;
                FastInput delayed=in;
                delayed.travel_mm=r.exit_mm+91;
                fast_route_tick(&late,&delayed);
                fast_route_tick(&late,&delayed);
                assert(late.phase==FAST_STRAIGHT);
                in.yaw_cdps=15000;
            }
            FastTarget out=fast_route_tick(&r,&in);
            assert(r.phase==FAST_ARC && r.arc_was_visual==(visual!=0) && r.prev_dir==-1);
            assert(out.yaw==0.f && out.speed>0.f);
        }
    }
}

static void test_short_pair_geometry(int gap_mm)
{
    /* Both ends of the short segment use the local radius; the isolated
     * third turn uses the profile radius. Exercise the actual entry threshold. */
    const RouteStep steps[]={{.action=ROUTE_LEFT, .dist_mm=904},
                             {.action=ROUTE_RIGHT, .dist_mm=gap_mm},
                             {.action=ROUTE_RIGHT, .dist_mm=689}};
    for (int phase=0;phase<2;++phase) {
        FastRoute gap;
        fast_route_init(&gap,steps,3,0,0,100);
        gap.step_idx=1;
        gap.phase=phase ? FAST_STRAIGHT : FAST_EXIT_SETTLE;
        FastInput in={.now=115,.speed=2.f,.dt_ms=2,.line_fresh=true,.line_near_x=46,.line_far_x=46};
        assert(fast_route_tick(&gap,&in).speed<=2.40f && !gap.anchored);
        gap.step_idx=2;
        if (gap.phase == FAST_STRAIGHT) {
            /* 689 mm can already be inside the unanchored braking envelope. */
            float arc = sqrtf(vm_lateral_limit()*car_model.radius);
            float speed = fast_route_tick(&gap,&in).speed;
            float room = .001f * (steps[2].dist_mm - gap.last_trigger_mm - 180);
            float expected = fminf(.001f*MYGO_FAST_SPEED_MM_S, vm_brake_envelope(room, in.speed, arc, .013f));
            assert(fabsf(speed - expected) < .001f);
            gap.step_base_odo_mm = 400; /* 1089 mm left, clear of pre-braking. */
        }
        assert(fast_route_tick(&gap,&in).speed==.001f*MYGO_FAST_SPEED_MM_S);
    }
    for (int i=0; i<3; ++i) {
        FastRoute r;
        fast_route_init(&r,steps,3,0,0,100);
        r.step_idx=i;
        r.anchored=true;
        r.anchor_odo_mm=1500;
        int dir = steps[i].action==ROUTE_LEFT ? 1 : -1;
        float radius = i==2 ? car_model.radius : fminf(.165f,car_model.radius);
        float speed = fminf(.001f*MYGO_FAST_SPEED_MM_S,sqrtf(vm_lateral_limit()*radius));
        if (i<2) speed = fminf(speed,fminf(2.40f,.001f*MYGO_SHORT_TURN_SPEED_MM_S));
        int base = MYGO_ARC_TRIGGER_MM+10+(int)lroundf((speed-2.f)*35.f)
                   -(int)lroundf(1000.f*(car_model.radius-radius));
        int trigger = base-(int)lroundf(1000.f*radius*sinf(pose_radians(-10000)));
        FastInput in={.now=120, .speed=speed, .heading_mdeg=-dir*12000,
                      .travel_mm=1500-trigger-1};
        FastTarget approach=fast_route_tick(&r,&in);
        if (i<2) assert(approach.speed<=2.40f);
        assert(r.phase==FAST_STRAIGHT && r.last_trigger_mm==base);
        ++in.travel_mm;
        fast_route_tick(&r,&in);
        assert(r.phase==FAST_ARC);
        in.now+=30;
        in.heading_mdeg=0;
        FastTarget out=fast_route_tick(&r,&in);
        assert(fabsf(out.speed-speed)<.0001f && fabsf(out.yaw-dir*speed/radius)<.001f);
    }
}

static void test_u_turn(void)
{
    RouteStep steps[15] = {[12]={.action=ROUTE_LEFT, .expected_ports=3},
                         {.action=ROUTE_LEFT, .expected_ports=3, .dist_mm=476},
                         {.action=ROUTE_RIGHT, .expected_ports=9, .dist_mm=467}};
    FastRoute r;
    fast_route_init(&r,steps,15,0,0,0);
    r.step_idx=12;
    r.anchored=true;
    r.anchor_odo_mm=1000;
    FastInput in={.now=100, .travel_mm=950, .speed=1.5f};
    fast_route_tick(&r,&in);
    int first=r.prev_anchor_mm;
    assert(r.phase==FAST_ARC && r.arc_is_u_turn && r.u_dist_mm==476);
    in.now+=50; in.heading_mdeg=45000; in.travel_mm+=130;
    fast_route_tick(&r,&in);
    in.now+=50; in.heading_mdeg=90000; in.travel_mm+=150;
    FastTarget out=fast_route_tick(&r,&in);
    assert(!out.fault && r.phase==FAST_ARC && !r.arc_prelook && r.step_idx==12);
    assert(fabsf(out.yaw-out.speed/.216f)<.001f);
    in.heading_mdeg=135000; in.travel_mm+=140;
    fast_route_tick(&r,&in);
    in.heading_mdeg=151999; in.travel_mm+=50;
    fast_route_tick(&r,&in); assert(!r.arc_prelook);
    in.heading_mdeg=152000;
    fast_route_tick(&r,&in); assert(r.arc_prelook);
    int expected=first+262+467;
    assert(!observe_center(&r,1,3,54,expected) && !r.next_anchored);
    assert(!observe_center(&r,2,9,54,expected+321) && !r.next_anchored);
    assert(!observe_center(&r,3,9,58,expected+320) && r.next_anchored);
    in.heading_mdeg=172000; in.travel_mm+=64;
    out=fast_route_tick(&r,&in);
    assert(!out.fault && r.phase==FAST_EXIT_SETTLE && r.step_idx==14 && r.corners==2);
    float dx = 130.f*cosf(pose_radians(22500)) + 150.f*cosf(pose_radians(67500))
             + 140.f*cosf(pose_radians(112500)) + 50.f*cosf(pose_radians(143499))
             + 64.f*cosf(pose_radians(162000));
    assert(fabsf(r.u_arc_dx_mm-dx)<.01f && r.u_entry_rem_mm==50);
    int exit_center = in.travel_mm-(int)lroundf(50.f-dx);
    assert(r.grid_heading==180000 && r.prev_anchor_mm==exit_center && r.step_base_odo_mm==exit_center);
    assert(!r.step_base_was_turn && r.step_base_visual && !r.arc_is_u_turn && !r.u_dist_mm);
    assert(r.anchored && r.anchor_odo_mm==expected+320);
    assert(r.arc_exit_step_idx==14);
    r.anchored=false;
    in.travel_mm=exit_center+steps[14].dist_mm;
    fast_route_tick(&r,&in);
    assert(r.phase==FAST_ARC && !r.arc_was_visual && r.arc_step_idx==14);
}

static void test_single_arc_boundaries(void)
{
    const struct { int first_action, distance, limit, direction; } cases[] = {
        {ROUTE_RIGHT,467,0,-1}, {ROUTE_LEFT,700,0,1}, {ROUTE_LEFT,476,1,1}
    };
    for (size_t i=0; i<sizeof cases/sizeof cases[0]; ++i) {
        RouteStep steps[]={{.action=cases[i].first_action}, {.action=ROUTE_LEFT,.dist_mm=cases[i].distance}};
        FastRoute r;
        fast_route_init(&r,steps,2,cases[i].limit,0,0);
        r.anchored=true; r.anchor_odo_mm=1000;
        FastInput in={.now=100,.travel_mm=950,.speed=1.5f};
        fast_route_tick(&r,&in);
        assert(r.phase==FAST_ARC && !r.arc_is_u_turn);
        int entry_trigger=r.last_trigger_mm;
        int dd=(int)lroundf(.8f*entry_trigger);
        in.travel_mm+=dd;
        in.heading_mdeg=cases[i].direction*40000;
        fast_route_tick(&r,&in);
        in.travel_mm+=dd;
        in.heading_mdeg=cases[i].direction*82000;
        FastTarget out=fast_route_tick(&r,&in);
        assert(!out.fault && r.phase==FAST_EXIT_SETTLE && r.step_idx==1 && r.corners==1);
        assert(r.grid_heading==cases[i].direction*90000 && !r.step_base_was_turn);
        float expected=cases[i].direction*dd*(sinf(pose_radians(20000))+sinf(pose_radians(61000)));
        assert(fabsf(r.arc_dy_mm-expected)<.001f);
        assert(r.step_base_odo_mm==in.travel_mm-(int)lroundf(fabsf(expected)));
    }
}

static void test_turn_trigger(void)
{
    const RouteStep steps[] = {{.action=ROUTE_LEFT,.expected_ports=3}};
    FastRoute r;
    fast_route_init(&r, steps, 1, 0, 0, 100);
    assert(!observe_center(&r, 1, 3, 50, 1000));
    assert(observe_center(&r, 2, 3, 51, 1000));
    FastInput in = {.now=180, .speed=1.5f, .travel_mm=0};
    fast_route_tick(&r, &in);
    int early = r.last_trigger_mm - (int)lroundf(1000.f * car_model.radius * sinf(-10.f * 3.14159265f / 180.f));
    assert(early > r.last_trigger_mm);
    in.travel_mm = 1000-early;
    r.closest_row = 66;
    fast_route_tick(&r, &in); assert(r.phase == FAST_STRAIGHT);
    FastRoute near = r;
    near.closest_row = 84;
    fast_route_tick(&near, &in); assert(near.phase == FAST_ARC);
    in.heading_mdeg = -15000;
    --in.travel_mm;
    fast_route_tick(&r, &in); assert(r.phase == FAST_STRAIGHT);
    ++in.travel_mm;
    fast_route_tick(&r, &in); assert(r.phase == FAST_ARC);
}

static void test_grid_absorption(void)
{
    const RouteStep step = {.action=ROUTE_LEFT, .expected_ports=3};
    FastRoute r;
    fast_route_init(&r, &step, 1, 0, 0, 100);
    /* Start with a learned -8 deg offset. Keep the raw IMU reading fixed. */
    r.straight_psi_bias = pose_radians(-8000);
    FastInput in = {.now=100, .dt_ms=2, .travel_mm=r.exit_mm+300, .speed=2.5f,
                    .heading_mdeg=r.grid_heading-8000, .line_fresh=true,
                    .line_near_x=45, .line_far_x=45};
    float initial = fabsf(r.straight_psi_bias);
    for (int i=0; i<500; ++i) {
        in.now += 2;
        float prior = pose_radians(r.grid_heading) + r.straight_psi_bias;
        FastTarget out = fast_route_tick(&r, &in);
        float sum = pose_radians(r.grid_heading) + r.straight_psi_bias;
        /* Only the 0.5 px line error changes the combined target. */
        assert(fabsf(sum - prior - 3.f*.0015f*.002f) < 1e-6f);
        assert(fabsf(out.yaw - 9.f*(atanf(5.5f*.0015f/in.speed) + sum -
                     pose_radians(in.heading_mdeg))) < 1e-5f);
        assert(abs(r.grid_adjust_mdeg) <= 22000);
    }
    assert(r.grid_heading <= -5000 && r.grid_heading >= -8000);
    assert(fabsf(r.straight_psi_bias) < initial);
    for (int sign=-1; sign<=1; sign+=2) {
        r.grid_adjust_mdeg = sign*21999;
        r.straight_psi_bias = pose_radians(sign*4000);
        in.heading_mdeg = r.grid_heading + sign*4000;
        in.now += 2;
        fast_route_tick(&r, &in);
        assert(r.grid_adjust_mdeg == sign*22000);
    }
}

static void test_long_settle_and_straight_bias(void)
{
    const RouteStep step = {.action=ROUTE_RIGHT,.expected_ports=9,.dist_mm=800};
    FastRoute r;
    fast_route_init(&r,&step,1,0,0,100);
    r.phase=FAST_EXIT_SETTLE;
    assert(!observe_center(&r,1,9,30,800));
    assert(!observe_center(&r,2,9,30,800) && !r.candidate && !r.anchored);
    assert(!observe_center(&r,3,9,36,800) && r.candidate);
    FastInput in={.now=180,.speed=2.f,.travel_mm=90,.heading_mdeg=-6000,
                  .line_fresh=true,.line_near_x=55,.line_far_x=55};
    r.straight_psi_bias=.1f;
    fast_route_tick(&r,&in);
    assert(r.phase==FAST_STRAIGHT && r.straight_psi_bias==0.f);
    for (int sign=-1;sign<=1;sign+=2) {
        r.straight_psi_bias=0.f;
        in.line_near_x=in.line_far_x=sign<0 ? 55 : 36;
        in.heading_mdeg=sign*9000;
        in.dt_ms=2; in.now+=1000;
        fast_route_tick(&r,&in);
        float first=3.0f*.003f*(45.5f-in.line_near_x)*.002f;
        assert(fabsf(r.straight_psi_bias-first)<.000001f);
        for (int i=0;i<1500;++i) {
            in.now+=2;
            fast_route_tick(&r,&in);
            assert(fabsf(r.straight_psi_bias)<=.14f);
        }
        assert(fabsf(r.straight_psi_bias-sign*.14f)<.000001f);
    }
}

static void test_exit_pd_and_finish(void)
{
    RouteStep turn={.action=ROUTE_LEFT}, finish={.action=ROUTE_STOP,.dist_mm=2000};
    FastRoute r;
    FastInput in={.now=100,.dt_ms=2,.speed=2.f,.heading_mdeg=82000,.yaw_rate=pose_radians(96000)};
    fast_route_init(&r,&turn,1,0,90000,0);
    r.phase=FAST_EXIT_SETTLE;
    float yaw=fast_route_tick(&r,&in).yaw;
    assert(yaw>=1.5f && yaw<=2.1f);
    for (int mode=0; mode<3; ++mode) {
        fast_route_init(&r,&finish,1,0,0,0);
        in.heading_mdeg=r.grid_heading;
        in.finish_cross_mm=mode==0 ? 220.f : 500.f;
        in.finish_ahead_mm=mode==0 ? 200.f : -200.f;
        in.travel_mm=mode==1 ? 1800 : 0;
        FastTarget out=fast_route_tick(&r,&in);
        assert(!out.fault && r.phase==FAST_STOP_BRAKE && r.fault_stopping==(mode==2));
        if (mode==2) {
            assert(r.fault_code==DISTANCE && r.step_idx==0);
            in.wheel_mps[0]=in.wheel_mps[1]=-.06f;
            fast_route_tick(&r,&in); assert(r.phase==FAST_HOLD);
            in.now+=399; fast_route_tick(&r,&in); assert(r.phase==FAST_HOLD);
            ++in.now; fast_route_tick(&r,&in); assert(r.phase==FAST_PARKED);
        } else assert(r.step_idx==1);
    }
}

static void test_off_line_speed(void)
{
    const RouteStep s={.action=ROUTE_RIGHT,.dist_mm=1200};
    float cruise = fminf(.001f*MYGO_FAST_SPEED_MM_S, vm_brake_envelope(.515f, 2.f,
                          sqrtf(vm_lateral_limit()*car_model.radius), .013f));
    float cap = fminf(cruise, fmaxf(1.55f, .78f * cruise));
    for (int anchor=0; anchor<=1; ++anchor) {
        FastRoute r;
        fast_route_init(&r,&s,1,0,0,100);
        r.anchored=anchor!=0;
        r.anchor_odo_mm=1200;
        FastInput in={.now=110,.speed=2.f,.line_fresh=true,.line_near_x=78,.line_far_x=46};
        assert(fabsf(fast_route_tick(&r,&in).speed - cap) < .0001f);
        in.line_near_x=46;
        in.line_fresh=false;
        assert(fabsf(fast_route_tick(&r,&in).speed - cap) < .0001f);
    }
}

static void test_outer_candidate_conflict(void)
{
    FastRoute r;
    fast_route_init(&r, MYGO_OUTER_CCW_PLAN, 5, 0, 0, 100);
    r.step_idx = r.corners = 2;
    /* Distances relative to the second turn's corrected base. */
    assert(!observe_center(&r, 1, 3, 42, 4063) && !r.candidate);
    assert(!observe_center(&r, 2, 3, 43, 4194) && !r.candidate);
    assert(!observe_center(&r, 3, 3, 44, 4195) && r.candidate);
    assert(!observe_center(&r, 4, 7, 45, 4275) && !r.candidate);
    assert(!observe_center(&r, 5, 3, 46, 4195) && !r.anchored && r.candidate);
    assert(!observe_center(&r, 6, 7, 47, 4195) && !r.candidate);
    assert(!observe_center(&r, 7, 3, 48, 4195) && !r.anchored);
    assert(observe_center(&r, 8, 3, 49, 4195) && r.anchored);
}

static void test_large_offset_learning(void)
{
    FastRoute r;
    fast_route_init(&r, MYGO_OUTER_CCW_PLAN, 5, 0, 0, 100);
    FastInput in = {.now=100, .dt_ms=2, .travel_mm=200, .speed=2.5f,
                    .heading_mdeg=-15000, .line_fresh=true,
                    .line_near_x=87, .line_far_x=71};
    for (int i=0; i<200; ++i) {
        in.now += 2;
        in.travel_mm += 5;
        FastTarget out = fast_route_tick(&r, &in);
        assert(!out.fault && r.phase == FAST_STRAIGHT);
    }
    assert(r.straight_psi_bias < -.05f && r.grid_heading < -500);
    assert(r.grid_heading == r.grid_adjust_mdeg);
}

static void test_occluded_first_ccw_turn(void)
{
    FastRoute r;
    fast_route_init(&r, MYGO_OUTER_CCW_PLAN, 5, 0, 0, 100);
    FastInput in = {.now=102, .dt_ms=2, .speed=.001f*MYGO_FAST_SPEED_MM_S,
                    .line_fresh=true, .line_near_x=46, .line_far_x=46};
    fast_route_tick(&r, &in);
    assert(r.corners == 0 && r.steps[0].dist_mm == 1740 && !r.anchored);
    const int trigger = r.last_trigger_mm; /* zero heading error */
    const int offsets[] = {71, 70, 60, -29, -30};
    for (unsigned i=0; i<sizeof offsets/sizeof offsets[0]; ++i) {
        in.travel_mm = 1740 - trigger - offsets[i];
        in.now += 2;
        FastTarget out = fast_route_tick(&r, &in);
        assert(!out.fault && r.corners == 0);
        if (offsets[i] > -30) {
            assert(r.phase == FAST_STRAIGHT && !r.anchored);
            if (offsets[i] > 70) assert(out.speed > 1.80f);
            else assert(out.speed > 0.f && out.speed <= 1.80f);
        } else {
            assert(r.phase == FAST_ARC && !r.arc_was_visual && r.direction == 1);
            assert(r.anchored && r.anchor_odo_mm == 1740);
        }
    }
}

static void test_occluded_long_turn(void)
{
    FastRoute r;
    fast_route_init(&r, MYGO_OUTER_CW_PLAN, 5, 0, 0, 100);
    FastInput in = {.now=102, .dt_ms=2, .speed=2.5f, .line_fresh=true,
                    .line_near_x=46, .line_far_x=46};
    fast_route_tick(&r, &in);
    in.travel_mm = r.steps[0].dist_mm - r.last_trigger_mm + 30;
    in.now += 2;
    FastTarget first = fast_route_tick(&r, &in);
    assert(!first.fault && r.phase == FAST_ARC && !r.arc_was_visual);
    assert(r.anchored && r.anchor_odo_mm == r.steps[0].dist_mm && r.direction == -1);

    fast_route_init(&r, MYGO_OUTER_CW_PLAN, 5, 0, 0, 100);
    in.travel_mm = 0;
    fast_route_tick(&r, &in);
    r.step_idx = r.corners = 1;
    r.step_base_odo_mm = 3000;
    int center = r.step_base_odo_mm + 1900;
    in.travel_mm = center - r.last_trigger_mm - 50;
    in.now += 2;
    FastTarget out = fast_route_tick(&r, &in);
    assert(!out.fault && out.speed <= 1.80f && !r.anchored && r.phase == FAST_STRAIGHT);
    in.travel_mm = center - r.last_trigger_mm + 30;
    in.now += 2;
    out = fast_route_tick(&r, &in);
    assert(!out.fault && r.phase == FAST_ARC && !r.arc_was_visual);
    assert(r.anchored && r.anchor_odo_mm == center && r.direction == -1);
}

static void test_align_grid(void)
{
    FastRoute r;
    fast_route_init(&r, MYGO_OUTER_CCW_PLAN, 5, 0, 90000, 100);
    r.step_idx = 1;
    r.step_base_odo_mm = 1600;
    assert(r.steps[1].action == ROUTE_LEFT && r.steps[1].dist_mm == 1940);
    r.anchored = true;
    fast_route_align_grid(&r, 2900, 100000);
    assert(r.grid_heading == 90000 && !r.grid_adjust_mdeg);
    r.anchored = false;
    fast_route_align_grid(&r, 3050, 100000);
    assert(r.grid_heading == 90000 && !r.grid_adjust_mdeg);
    fast_route_align_grid(&r, 2900, 100000);
    assert(r.grid_heading == 91500 && r.grid_adjust_mdeg == 1500);
    r.step_idx = 4;
    assert(r.steps[4].action == ROUTE_STOP);
    fast_route_align_grid(&r, r.step_base_odo_mm + r.steps[4].dist_mm - 490, 100000);
    assert(r.grid_heading == 93000 && r.grid_adjust_mdeg == 3000);

    for (int biased = 0; biased <= 1; ++biased) {
        fast_route_init(&r, MYGO_OUTER_CCW_PLAN, 5, 0, 90000, 100);
        r.step_idx = 1;
        r.step_base_odo_mm = 1600;
        r.exit_mm = 2000;
        r.straight_psi_bias = biased ? -.07f : 0.f;
        for (int i = 0; i < 8; ++i) {
            int before = r.grid_heading;
            float bias = r.straight_psi_bias;
            fast_route_align_grid(&r, 2200, 80000);
            assert(r.grid_heading < before && before - r.grid_heading <= 1500);
            assert(r.straight_psi_bias >= bias && r.straight_psi_bias <= 0.f);
        }
        assert(r.grid_heading >= 80000 && r.grid_heading <= 82000);
        assert(r.straight_psi_bias == 0.f);
    }
    for (int sign = -1; sign <= 1; sign += 2) {
        fast_route_init(&r, MYGO_OUTER_CCW_PLAN, 5, 0, 90000, 100);
        r.step_idx = 1;
        r.step_base_odo_mm = 1600;
        r.exit_mm = 2000;
        fast_route_align_grid(&r, 2149, 90000 + sign*10000);
        assert(r.grid_heading == 90000 && !r.grid_adjust_mdeg);
        fast_route_align_grid(&r, 2150, 90000 + sign*25001);
        assert(r.grid_heading == 90000 && !r.grid_adjust_mdeg);
        for (int i = 0; i < 16; ++i) {
            fast_route_align_grid(&r, 2150, r.grid_heading + sign*25000);
            assert(abs(r.grid_adjust_mdeg) <= 22000);
        }
        assert(r.grid_adjust_mdeg == sign*22000);
        assert(r.grid_heading == 90000 + sign*22000);
    }
}

int main(void)
{
    test_align_grid();
    test_outer_candidate_conflict();
    test_large_offset_learning();
    test_occluded_first_ccw_turn();
    test_occluded_long_turn();
    test_long_settle_and_straight_bias();
    test_exit_pd_and_finish();
    test_observation_heading();
    test_distance_windows();
    test_asymmetric_window();
    test_far_rows();
    test_outer_plans();
    test_unanchored_braking();
    test_clipped_ports();
    test_turn_trigger();
    test_grid_absorption();
    test_arc_prelook();
    test_outer_corner_ports();
    test_short_turn_bridge();
    test_off_line_speed();
    test_settle_confirmation_and_overrun();
    test_refine_anchor();
    test_settle_direction();
    test_short_pair_geometry(426);
    test_short_pair_geometry(589);
    test_u_turn();
    test_single_arc_boundaries();
    const RouteStep route[] = {
        {.action=ROUTE_LEFT,.expected_ports=3,.forbidden_ports=4},
        {.action=ROUTE_RIGHT,.expected_ports=9}
    };
    FastRoute r;
    fast_route_init(&r,route,2,0,0,100);
    JunctionView j = {.detected=1,.cy=28,.confidence=90,.ports=3};
    assert(!fast_route_observe(&r,0,1,90,0,r.grid_heading,j));
    assert(!fast_route_observe(&r,1,1,110,0,r.grid_heading,j) && r.candidate);
    fast_route_init(&r,route,2,0,0,100);
    j.ports=7;
    assert(!fast_route_observe(&r,0,1,110,0,r.grid_heading,j));
    j.ports=3;
    assert(!fast_route_observe(&r,0,2,125,0,r.grid_heading,j));
    assert(!fast_route_observe(&r,0,2,125,0,r.grid_heading,j));
    assert(!fast_route_observe(&r,0,3,140,100,r.grid_heading,j));
    assert(fast_route_observe(&r,0,4,155,120,r.grid_heading,j));
    int anchor=r.anchor_odo_mm;
    FastInput in={.now=170,.speed=1.5f,.travel_mm=anchor-200,.dt_ms=2};
    fast_route_tick(&r,&in);
    assert(r.phase==FAST_ARC && r.step_idx==0);
    in.heading_mdeg=-15001;
    assert(fast_route_tick(&r,&in).fault==TURN_LIMIT);
    in.now=400;
    in.travel_mm=anchor+40;
    in.heading_mdeg=82000;
    fast_route_tick(&r,&in);
    assert(r.phase==FAST_EXIT_SETTLE && r.step_idx==1 && !r.anchored);
    assert(r.prev_anchor_mm==anchor && r.step_base_odo_mm==in.travel_mm-(int)lroundf(.75f*r.last_trigger_mm) && !r.step_base_was_turn);
    FastRoute long_exit=r;
    j.ports=9; j.cy=55; j.confidence=90;
    int range=vision_ground_range_mm(j.cy);
    assert(!fast_route_observe(&r,1,5,r.arc_end_ms-26,anchor+450-range,r.grid_heading,j));
    assert(!fast_route_observe(&r,0,5,r.arc_end_ms-31,anchor+450-range,r.grid_heading,j));
    assert(!fast_route_observe(&r,0,6,r.arc_end_ms-4,anchor+239-range,r.grid_heading,j));
    j.ports=3;
    assert(!fast_route_observe(&r,0,7,r.arc_end_ms-4,anchor+450-range,r.grid_heading,j));
    j.ports=9;
    assert(!fast_route_observe(&r,0,8,r.arc_end_ms-4,anchor+240-range,r.grid_heading,j) && r.candidate);
    assert(fast_route_observe(&r,1,9,r.arc_end_ms+10,anchor+240-range,r.grid_heading,j));
    int second=r.anchor_odo_mm;
    in.now=420;
    in.travel_mm=long_exit.exit_mm+29; in.heading_mdeg=90000;
    fast_route_tick(&r,&in); assert(r.phase==FAST_EXIT_SETTLE);
    ++in.travel_mm; in.heading_mdeg=77999;
    fast_route_tick(&r,&in); assert(r.phase==FAST_EXIT_SETTLE);
    in.heading_mdeg=78000;
    fast_route_tick(&r,&in); assert(r.phase==FAST_ARC && r.prev_anchor_mm==second);
    assert(r.arc_start_heading==78000);
    in.heading_mdeg=93001;
    assert(fast_route_tick(&r,&in).fault==TURN_LIMIT);

    in.heading_mdeg=long_exit.grid_heading;
    in.travel_mm=long_exit.exit_mm+90; in.now=470;
    fast_route_tick(&long_exit,&in); assert(long_exit.phase==FAST_STRAIGHT);
    assert(!fast_route_observe(&long_exit,1,9,469,anchor+450-range,long_exit.grid_heading,j));
    assert(fast_route_observe(&long_exit,1,10,485,anchor+450-range,long_exit.grid_heading,j));

    /* Crossing a through junction suppresses its center even when the next
     * exposure arrives beyond the old time gate. */
    RouteStep through[]={{.action=ROUTE_STRAIGHT,.expected_ports=13},route[1]};
    FastRoute tee;
    fast_route_init(&tee,through,2,0,0,UINT32_MAX-20);
    j.ports=13; j.cy=66;
    range=vision_ground_range_mm(j.cy);
    assert(!fast_route_observe(&tee,0,1,5,300-range,tee.grid_heading,j) && !tee.anchored);
    assert(fast_route_observe(&tee,0,2,20,300-range,tee.grid_heading,j));
    in.travel_mm=359; in.now=105; in.heading_mdeg=tee.grid_heading;
    fast_route_tick(&tee,&in); assert(tee.step_idx==0);
    in.travel_mm=360; in.now+=2;
    fast_route_tick(&tee,&in); assert(tee.step_idx==1 && !tee.anchored);
    j.ports=9;
    assert(!fast_route_observe(&tee,1,3,108,539-range,tee.grid_heading,j));
    assert(!fast_route_observe(&tee,1,4,120,540-range,tee.grid_heading,j));
    assert(fast_route_observe(&tee,1,5,135,540-range,tee.grid_heading,j));

    FastRoute straight;
    fast_route_init(&straight,route,2,0,0,100);
    FastInput lane={.now=120,.speed=2.f,.line_fresh=true,.line_near_x=15,.line_far_x=15};
    float target=atanf(5.5f*.003f*(45.5f-15.f)/lane.speed);
    assert(fabsf(fast_route_tick(&straight,&lane).yaw-fminf(2.1f,9.f*target))<.0001f);
    lane.heading_mdeg=pose_mdeg(target);
    float yaw=fast_route_tick(&straight,&lane).yaw;
    assert(straight.straight_psi_bias>0.f && fabsf(yaw-9.f*straight.straight_psi_bias)<.0001f);
    lane.heading_mdeg=22500;
    assert(fast_route_tick(&straight,&lane).yaw<0.f);
    lane.line_near_x=lane.line_far_x=78;
    assert(fast_route_tick(&straight,&lane).yaw==-2.1f);
    lane.heading_mdeg=-22500;
    assert(fast_route_tick(&straight,&lane).yaw>0.f);
    lane.line_fresh=false;
    lane.heading_mdeg=370000;
    assert(fabsf(fast_route_tick(&straight,&lane).yaw-pose_radians(-30000))<.0001f);
    RouteView view={.valid=COMPONENT_STEM,.support=60,.far_x=45};
    view.support=16;
    assert(fast_lane_usable(view,0));
    view.valid=PAIRED_GAP; assert(fast_lane_usable(view,0));
    view.valid=3; assert(fast_lane_usable(view,0));
    view.valid=PAIRED_FAR; view.support=12; view.far_x=45;
    assert(fast_lane_usable(view,10000));
    view.support=9; assert(!fast_lane_usable(view,10000));
    view.support=32; view.far_x=15;
    assert(!fast_lane_usable(view,0));
    view.far_x=79; assert(fast_lane_usable(view,-20000));
    view.far_x=80; assert(!fast_lane_usable(view,0));
    view.valid=1; view.far_x=92; view.support=20;
    assert(fast_lane_usable(view,22000) && fast_lane_usable(view,-25000));
    view.support=40;
    assert(fast_lane_usable(view,25000) && fast_lane_usable(view,-30000));
    assert(!fast_lane_usable(view,32000));
    view.valid=COMPONENT_STEM; view.far_x=45; view.support=52;
    assert(fast_lane_usable(view,25000) && !fast_lane_usable(view,32000));
    view.support=20;
    assert(!fast_lane_usable(view,25000));
    view.valid=1;
    view.far_x=0; view.support=14; assert(fast_lane_usable(view,20000));
    view.far_x=95; assert(fast_lane_usable(view,-20000));
    view.far_x=96; assert(!fast_lane_usable(view,0));
    view.far_x=0; view.support=13; assert(!fast_lane_usable(view,0));
    assert(!r.fault_stopping && !r.fault_code);
    fast_route_trigger_stop(&r,&in,NO_LINE);
    assert(r.phase==FAST_STOP_BRAKE && !r.settled_ms);
    fast_route_trigger_stop(&r,&in,WRONG_WAY);
    assert(r.fault_stopping && r.fault_code==NO_LINE);
    in.wheel_mps[0]=.22f; in.wheel_mps[1]=-.22f;
    for(int i=0;i<20;++i) fast_route_tick(&r,&in);
    assert(r.settled_ms==0 && r.phase==FAST_STOP_BRAKE);
    in.wheel_mps[0]=-.06f; in.wheel_mps[1]=-.06f;
    fast_route_tick(&r,&in);
    assert(r.phase==FAST_HOLD);
    in.now+=399; fast_route_tick(&r,&in); assert(r.phase==FAST_HOLD);
    ++in.now; fast_route_tick(&r,&in); assert(r.phase==FAST_PARKED && r.fault_stopping && r.fault_code==NO_LINE);

    MotionServo servo={.forward=2.5f};
    int goal[2];
    for(int i=1;i<=40;++i) {
        float before=servo.forward;
        fast_stop_targets(&servo,0.f,.976f,60.f,.002f,goal);
        float rate=(before-servo.forward)/.002f;
        assert(fabsf(rate-fminf(8.f,i*.32f))<.001f);
        assert(servo.stopping && goal[0]>=0 && goal[1]>=0);
    }
    assert(car_model.brake==9.f);
    int rows[]={9,16,24,28,40,58,98};
    int ranges[]={944,724,568,511,389,281,162};
    for(int i=0;i<7;++i) assert(vision_ground_range_mm(rows[i])==ranges[i]);
    assert(vision_ground_range_mm(0)==vision_ground_range_mm(8));
    assert(vision_ground_range_mm(120)==vision_ground_range_mm(119));
    for(int y=9;y<=119;++y) assert(vision_ground_range_mm(y)<vision_ground_range_mm(y-1));
    puts("PASS test_fast_route: first CCW turn fallback, 180 mm pre-brake, grid alignment, bias, limits, CCW/CW windows and fallbacks");
    return 0;
}
#endif
