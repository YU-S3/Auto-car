/* Host-only exercise of the actual R8 control tick. No hardware I/O. */
#include <assert.h>
#include <stdio.h>
#include "../app/vehicle_app.c"

int16_t r8_raw[6];
static uint32_t now;
static int pulses[2], gyro, cuts;
uint32_t board_now_ms(void) { return now; }
bool board_key_pressed(void) { return false; }
int board_battery_cv(void) { return 840; }
bool board_drive_expired(void) { return false; }
bool board_fan_signal_ok(void) { return true; }
void board_drive_cut(void) { ++cuts; }
bool board_drive_apply(int left, int right, int fan)
{
    (void)left; (void)right; (void)fan;
    return true;
}
void board_encoder_delta(int d[2]) { d[0]=pulses[0]; d[1]=pulses[1]; }
bool board_imu_sample(int a[3], int g[3])
{
    a[0]=a[1]=g[0]=g[1]=0;
    a[2]=1000; g[2]=gyro;
    return true;
}
bool board_io_init(void) { return true; }
bool board_drive_init(void) { return true; }
bool board_camera_init(void) { return true; }
void board_wheels_off(void) {}
void board_fan_service(void) {}
bool board_camera_take_fields(uint8_t p[BOARD_FRAME_BYTES], uint8_t q[BOARD_FRAME_BYTES],
                              bool *has_next, BoardCameraField fields[2])
{
    (void)p; (void)q; (void)has_next; (void)fields;
    return false;
}
void board_display_init(void) {}
void board_display_status(const char *s, unsigned fault) { (void)s; (void)fault; }
void board_display_monitor(const BoardDisplayTelemetry *t, uint8_t page) { (void)t; (void)page; }

static Vehicle fixture(void)
{
    now=1000; cuts=0; cpu0_shutdown=0;
    r8_sum[0]=r8_sum[1]=0;
    pulses[0]=pulses[1]=gyro=0;
    Vehicle v={.last_tick=now,.next_tick=now+2,.imu_ms=now,.imu_seen=true,
        .gravity_mg={0,0,1000},.bias_samples=128,.fan_duty=FAN_RUN_PERMILLE,
        .fan_ramp_ms=FAN_LEAD_MS,.photo_line_ms=now,.photo_start_ms=now};
    v.route.phase=STRAIGHT;
    v.servo.forward=1.2f;
    fast_route_init(&v.fast,MYGO_OUTER_CCW_PLAN,5,0,0,now);
    return v;
}

static void test_encoder(void)
{
    Vehicle v=fixture();
    v.fast.phase=FAST_ARC; v.fast.direction=1;
    v.wheel[0]=(WheelLoop){.speed=12000,.sign=1,.sign_ms=1000};
    v.wheel[1].speed=39790;
    pulses[0]=-204; pulses[1]=329;
    gyro=v.yaw_cdps=50638;
    now+=2;
    control_tick(&v,now);
    WheelLoop *w=&v.wheel[0];
    assert(w->glitch_this_tick && w->glitch_streak==1 && w->speed==12000);
    assert(!v.wheel[1].glitch_this_tick && r8_sum[0]==-204);
    assert(v.count[0]==96 && v.count[1]==329 && vehicle_odo(&v)>0);
    assert(v.yaw_cdps==gyro && !v.route.fault && !cuts);
    assert(!wheel_direction_fault(w,12000,380,true,2) && !w->rev_ms);
    /* The clean positive wheel pair can take over, subject to the physical cap. */
    wheel_observe(w,83,LEFT_COUNTS_PER_REV,2);
    assert(!w->glitch_this_tick && !w->glitch_streak);
    now+=2; update_inertial(&v,true);
    assert(v.yaw_cdps>gyro);
    v.wheel[0].speed=0; v.wheel[1].speed=60000;
#if MYGO_FAST_PLAN_MODE == 4
    /* V34: the 2 ms slope cap applies first, then the absolute yaw cap. */
    int previous_yaw=v.yaw_cdps;
    now+=2; update_inertial(&v,true);
    assert(v.yaw_cdps==previous_yaw+36000);
#endif
    now+=2; update_inertial(&v,true);
    assert(v.yaw_cdps==(int)(1.35f*car_model.yaw_max*(18000.f/3.14159265f)));
    v.wheel[0].speed=-1;
    now+=5; update_inertial(&v,true);
    assert(v.yaw_cdps==gyro);
    puts("PASS encoder: -204 raw, +96 odo, +12000 mrps, gyro preserved");
}

static void test_startup_glitches(void)
{
    Vehicle v=fixture();
    v.wheel[0].sign=1;
    for (int k=1;k<=10;++k) {
        int delta[2]={-361,0};
        observe_wheels(&v,delta,2);
        assert(v.wheel[0].glitch_this_tick && v.wheel[0].glitch_streak==k);
        assert(v.wheel[0].speed==0 && delta[0]==0);
    }
    int d[2]={-1, MYGO_DEFAULT_MAX_WHEEL_MRPS > 48000 ? 800 : 500};
    v.wheel[1].speed=12000;
    observe_wheels(&v,d,2);
    assert(v.wheel[0].glitch_this_tick && d[0]==0);
    assert(v.wheel[1].glitch_this_tick && d[1]==101);
    v.wheel[0].speed=-6000;
    d[0]=-48;
    observe_wheels(&v,d,2);
    assert(v.wheel[0].glitch_this_tick && d[0]==0);
    puts("PASS startup: 10 negative samples held at zero, both signs covered");
}

static void test_spike_limit(void)
{
    /* 4000 pulses/rev at 2 ms gives exact 125 mrps increments. */
    WheelLoop w={.sign=1};
#if MYGO_DEFAULT_MAX_WHEEL_MRPS >= 75000
    w.speed=70000;
    for (int steps=560; steps<=600; ++steps) {
        wheel_observe(&w,steps,4000,2);
        assert(!w.glitch_this_tick && !w.glitch_streak && w.speed>=70000);
    }
    assert(w.speed>74000);
#endif
#if MYGO_DEFAULT_MAX_WHEEL_MRPS > 48000
    const int edge=(MYGO_DEFAULT_MAX_WHEEL_MRPS+8000)/125;
    /* Approach the absolute limit without crossing the +10 rps jump limit. */
    w.speed=edge*125-1000;
#else
    const int edge=440;
#endif
    wheel_observe(&w,edge,4000,2);
    assert(!w.glitch_this_tick && !w.glitch_streak);
    int held=w.speed;
    wheel_observe(&w,edge+1,4000,2);
    assert(w.glitch_this_tick && w.glitch_streak==1 && w.speed==held);
    printf("PASS wheel spike boundary: %d accepted, %d held (mrps)\n",edge*125,(edge+1)*125);
}

#if MYGO_FAST_PLAN_MODE == 4
static void test_spike_burst(void)
{
    assert(MYGO_DEFAULT_MAX_WHEEL_MRPS==82000);
    WheelLoop w={.sign=1,.speed=82000};
    for (int k=1;k<=300;++k) {
        wheel_observe(&w,721,4000,2); /* 90125 mrps, jump below 10 rps */
        assert(w.glitch_this_tick && w.speed==82000);
        assert(w.glitch_streak==(k<255 ? k : 255));
    }
    wheel_observe(&w,656,4000,2);
    assert(!w.glitch_this_tick && !w.glitch_streak && w.speed==82000);
    puts("PASS spike burst: 300 rejected, saturation and recovery");
}

static void test_high_speed_emi(void)
{
    WheelLoop w={.sign=1,.speed=61000};
    wheel_observe(&w,608,4000,2); /* 76000 mrps */
    assert(w.glitch_this_tick && w.glitch_streak==1 && w.speed==61000);
    wheel_observe(&w,568,4000,2); /* +10000 is still accepted */
    assert(!w.glitch_this_tick && !w.glitch_streak && w.speed==62600);
    puts("PASS high speed EMI: 61 -> 76 rps rejected");
}

static void test_idle_emi(void)
{
    WheelLoop w={0};
    wheel_observe(&w,208,4000,2);
    assert(w.glitch_this_tick && w.glitch_streak==1 && !w.speed);
    wheel_observe(&w,-208,4000,2);
    assert(w.glitch_this_tick && w.glitch_streak==2 && !w.speed);
    wheel_observe(&w,0,4000,2);
    assert(!w.glitch_this_tick && !w.glitch_streak && !w.speed);
    puts("PASS idle EMI: +/-26 rps rejected");
}
#endif

static void test_forward_acceleration(void)
{
    WheelLoop w={.speed=18780,.sign=1};
    for (int k=1;k<=6;++k) {
        wheel_observe(&w,300,LEFT_COUNTS_PER_REV,2);
        assert(!w.glitch_this_tick && w.glitch_streak==0);
        assert(w.speed==18780+k*1600);
    }
    assert(w.speed>25000);
    printf("PASS forward acceleration: 18780 -> %d mrps in six ticks\n",w.speed);
}

static void test_reverse(void)
{
    WheelLoop w={.speed=12000,.sign=1,.sign_ms=1000};
    for (int k=1;k<=15;++k) {
        wheel_observe(&w,-204,LEFT_COUNTS_PER_REV,2);
        assert(w.glitch_this_tick && w.glitch_streak==k && w.speed==12000);
        assert(!wheel_direction_fault(&w,12000,380,true,2) && w.rev_ms==0);
    }
    wheel_observe(&w,-204,LEFT_COUNTS_PER_REV,2);
    assert(!w.glitch_this_tick && !w.glitch_streak && w.speed < -2500);
    assert(!wheel_direction_fault(&w,12000,380,true,2) && w.rev_ms==2);
    for (int ms=4;ms<=250;ms+=2) {
        wheel_observe(&w,-204,LEFT_COUNTS_PER_REV,2);
        assert(w.tracking_reverse && !w.glitch_this_tick && w.speed < -2500);
        assert(wheel_direction_fault(&w,12000,380,true,2)==(ms==250));
        assert(w.rev_ms==ms);
    }
    int prior=w.speed;
    wheel_observe(&w,1,LEFT_COUNTS_PER_REV,2);
    assert(!w.tracking_reverse && !w.glitch_this_tick && !w.glitch_streak);
    assert(w.speed==prior+1600);
    w.glitch_this_tick=true;
    assert(!wheel_direction_fault(&w,12000,380,true,2) && !w.rev_ms);
    w=(WheelLoop){.speed=-2500,.sign=1,.sign_ms=1000};
    assert(!wheel_direction_fault(&w,12000,380,true,2) && !w.rev_ms);
    Vehicle v=fixture();
    v.wheel[0]=(WheelLoop){.speed=-6000,.sign=1,.sign_ms=1000,.tracking_reverse=true};
    v.wheel[1].speed=6000;
    pulses[0]=-48; pulses[1]=51;
    for (int ms=2;ms<=250;ms+=2) {
        now+=2; control_tick(&v,now);
        assert(v.wheel[0].rev_ms==ms);
        if (ms<250) assert(!cuts && !v.route.fault);
    }
    assert(cuts && v.route.phase==FAULT && v.route.fault==WRONG_WAY);
    assert(!v.duty[0] && !v.duty[1] && !v.fan_duty);
    puts("PASS reverse: 248 ms running, 250 ms WRONG_WAY and cut");
}

static void test_imu_heading(void)
{
    for (int dir=-1;dir<=1;dir+=2) {
        Vehicle v=fixture();
        gyro=dir*150000; now+=2; control_tick(&v,now);
        assert(v.yaw_cdps==dir*36000 && v.route.heading_mdeg==dir*360);
        assert(!cuts && !v.route.fault && !v.fast.fault_stopping);
        gyro=0; now+=2; control_tick(&v,now);
        assert(v.yaw_cdps==0 && v.route.heading_mdeg==dir*720);
        FastInput in={.now=now,.dt_ms=2,.heading_mdeg=dir*35001,.speed=2.f,.wheel_mps={2.f,2.f}};
        fast_route_tick(&v.fast,&in);
        assert(v.fast.head_err_ms==2 && !v.fast.fault_stopping);
        in.now+=2; in.heading_mdeg=dir*35000;
        fast_route_tick(&v.fast,&in);
        assert(!v.fast.head_err_ms && !v.fast.fault_stopping);
        in.heading_mdeg=dir*35001;
        for (int ms=2;ms<=40;ms+=2) {
            in.now+=2; fast_route_tick(&v.fast,&in);
            if (ms<40) assert(!v.fast.fault_stopping && v.fast.head_err_ms==ms);
        }
        assert(v.fast.phase==FAST_STOP_BRAKE && v.fast.fault_code==WRONG_WAY);
    }
    puts("PASS IMU: +/-36000 cdps in 2 ms, 35 deg reset, 40 ms WRONG_WAY");
}

#if MYGO_FAST_PLAN_MODE == 4
#include "../board/imu_profile.h"
#include <string.h>
static void test_survey_recorder(void)
{
    assert(MYGO_GYRO_SCALE_PERMILLE==1003);
    assert(mygo_gyro_cdps(1000)==7021 && mygo_gyro_cdps(-1000)==-7021);
    assert(!strcmp(FAST_WAIT_TEXT,"V37 5.0 WAIT S3 "));
    Vehicle v=fixture();
    fast_route_init(&v.fast,MYGO_FINAL_28CORNER_PLAN,MYGO_FINAL_28CORNER_STEP_COUNT,0,0,now);
    v.route.phase=WAIT;
    r8_sample(&v,now);
    assert(r8_status[23]==0x52380037 && r8_status[28]==42 && v.fast.step_idx==0);
    v.route.phase=STRAIGHT;
    nr=dr=0;
    for (unsigned ms=0;ms<=29000;ms+=2) {
        unsigned before=nr;
        if (ms<28700) {
            unsigned idx=ms/700, t=ms%700;
            v.fast.step_idx=(int)idx;
            v.fast.anchored=t>=450 && t<600;
            v.fast.phase=t<520 ? FAST_STRAIGHT : t<600 ? FAST_ARC : FAST_EXIT_SETTLE;
        }
        if (ms==28800) {
            v.fast.step_idx=42;
            v.fast.phase=FAST_STOP_BRAKE;
            v.fast.anchored=false;
            v.fast.arc_was_visual=true;
            r8_fresh=true;
        }
        if (ms==29000) { v.fast.phase=FAST_PARKED; v.route.phase=PARKED; }
        ++r8_sum[0];
        r8_sample(&v,now+ms);
        assert(!dr && nr<=RA+RB+RC);
        if (ms==14) assert(nr==1);
        if (ms==16) assert(nr==2 && r8_a[1].delta[0]==8);
        if (ms==28800 || ms==29000) {
            assert(nr==before+1);
            unsigned i=nr-1;
            volatile R8Row *w=i<RA ? &r8_a[i] : i<RA+RB ? &r8_b[i-RA] : &r8_c[i-RA-RB];
            unsigned f=w->flags;
            assert((w->ms|((f>>15)<<16))==ms);
            assert(((f>>3)&63u)==(unsigned)v.fast.step_idx);
            assert(((f>>12)&3u)==(ms==29000 ? 2u : 1u));
            if (ms==28800) {
                assert((f&7)==FAST_STOP_BRAKE && (f&0xce00)==0x4200);
                assert(r8_status[23]==0x52380037 && r8_status[28]==42);
            }
        }
    }
    unsigned full_rows=nr;
    /* Exercise the 17-bit format separately from the 29 s capacity test. */
    nr=dr=0;
    v.route.phase=STRAIGHT;
    v.fast.phase=FAST_STRAIGHT;
    v.fast.step_idx=41;
    r8_sample(&v,now+65534u);
    assert(nr==1 && r8_status[28]==41 && !(r8_a[0].flags&0x8000u));
    r8_sample(&v,now+65536u);
    assert(nr==2 && r8_a[1].ms==0 && (r8_a[1].flags&0x8000u));
    v.fast.step_idx=42;
    v.fast.phase=FAST_STOP_BRAKE;
    r8_sample(&v,now+75000u);
    assert(nr==3 && (r8_a[2].ms|((r8_a[2].flags>>15)<<16))==75000u);
    assert((r8_a[2].flags&0xce07u)==(0xc200u|FAST_STOP_BRAKE));
    assert(((r8_a[2].flags>>3)&63u)==42u && r8_status[28]==42 && !dr);
    printf("PASS Mode 4 log: %u rows in 29 s, 16 ms, no drops, 75000 ms step 42, Z scale 1003\n",full_rows);
}
#elif MYGO_FAST_PLAN_MODE == 3
static void test_survey_recorder(void)
{
    Vehicle v=fixture();
    fast_route_init(&v.fast,MYGO_SURVEY_6CORNER_PLAN,MYGO_SURVEY_6CORNER_STEP_COUNT,0,0,now);
    nr=dr=0;
    for (int ms=0;ms<=8300;ms+=2) {
        unsigned before=nr;
        if (ms==2) v.fast.anchored=true;
        if (ms==4) v.fast.phase=FAST_ARC;
        if (ms==6) {
            v.fast.phase=FAST_EXIT_SETTLE; v.fast.step_idx=1;
            v.fast.corners=1; v.fast.anchored=false;
        }
        if (ms==8294) { v.fast.step_idx=8; v.fast.corners=5; v.fast.phase=FAST_STRAIGHT; }
        if (ms==8296) { v.fast.step_idx=9; v.fast.corners=6; }
        if (ms==8298) { v.fast.step_idx=10; v.fast.phase=FAST_STOP_BRAKE; }
        if (ms==8300) { v.fast.phase=FAST_PARKED; v.route.phase=PARKED; }
        ++r8_sum[0]; ++r8_sum[1];
        r8_sample(&v,now+(uint32_t)ms);
        if (ms<=6 || ms>=8294) assert(nr==before+1);
        if (ms==8) assert(nr==4);
        if (ms==10) assert(nr==5 && r8_a[4].delta[0]==2);
    }
    assert(!dr && nr>RA+RB && nr<=RA+RB+RC);
    volatile R8Row *last=&r8_c[nr-RA-RB-1];
    assert(last->ms==8300 && (last->flags&7)==FAST_PARKED);
    assert(((last->flags>>3)&15)==10 && ((last->flags>>7)&3)==2);
    assert(r8_status[23]==0x52380019 && r8_status[28]==10);
    assert(((last[-3].flags>>3)&15)==8 && ((last[-2].flags>>3)&15)==9);
    printf("PASS survey log: %u rows in 8300 ms, no drops, intact STOP flags\n",(unsigned)nr);
}
#endif

int main(void)
{
#if MYGO_FAST_PLAN_MODE == 3 || MYGO_FAST_PLAN_MODE == 4
    test_survey_recorder();
#endif
    test_encoder();
    test_startup_glitches();
    test_spike_limit();
#if MYGO_FAST_PLAN_MODE == 4
    test_spike_burst();
    test_high_speed_emi();
    test_idle_emi();
#endif
    test_forward_acceleration();
    test_reverse();
    test_imu_heading();
    return 0;
}
