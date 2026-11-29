#include <assert.h>
#include <stdio.h>
#include "vision.h"
#include "control.h"
#include "wheel_speed.h"
static RouteView stripe_image={1,STRAIGHT_CENTRE_X,STRAIGHT_CENTRE_X,-1,-1,-1,160,60};
static void tick(RouteControl *s,RouteView v,int key,int left,int right){
    route_decide(s,v,1,key,810,100,left,right,1);
}
int main(void){
    /* The read begins at 100, completes at 116; current time must be taken
       after completion. The same calculation crosses a 32-bit STM wrap. */
    assert(!sample_is_fresh(116u,100u,220u));
    assert(sample_is_fresh(116u,117u,220u));
    assert(sample_is_fresh(0xfffffff0u,0x10u,40u));
    assert(!sample_is_fresh(0xfffffff0u,0x100u,40u));
    RouteControl s={0};
    for(int i=0;i<10;i++)tick(&s,stripe_image,1,0,0);
    assert(s.phase==WAIT && !s.left_command);
    for(int i=0;i<5;i++)tick(&s,stripe_image,0,0,0);
    for(int i=0;i<3;i++)tick(&s,stripe_image,1,0,0);
    tick(&s,stripe_image,0,0,0);assert(s.phase==STRAIGHT);
    RouteView v=stripe_image;v.side_y=61;
    tick(&s,v,0,300,310);assert(s.phase==STRAIGHT && s.left_command==8000 && s.right_command==8000);
    v.side_y=-1; tick(&s,v,0,308,318);
    route_decide(&s,v,0,0,810,60,320,325,1);
    assert(s.left_command==GAP_SPEED && s.misses==1);
    route_decide(&s,v,0,0,810,60,340,345,1);
    assert(s.left_command==GAP_SPEED && s.misses==2);
    v.near_x=v.far_x=58;tick(&s,v,0,500,500);assert(s.left_command>s.right_command);
    int left_count=0,right_count=0;
    const int distances[]={30000,55000,111000,55000};
    for(int corner=0;corner<4;corner++){
        left_count+=distances[corner];right_count+=distances[corner];
        v=stripe_image;v.diode_y=54;v.side_y=66;
        for(int frame=0;frame<20;frame++)tick(&s,v,0,left_count+10*frame,right_count+10*frame);
        assert(s.phase==STRAIGHT && s.left_command>=7998 && s.right_command>=7998);
        v.elbow_y=66;
        tick(&s,v,0,left_count,right_count);tick(&s,v,0,left_count,right_count);
        assert(s.phase==STRAIGHT); /* diode on a through-line */
        v.diode_y=-1;
        tick(&s,v,0,left_count,right_count);
        left_count+=100;right_count+=105;
        tick(&s,v,0,left_count,right_count);
        assert(s.phase==APPROACH && s.approach_count==3738);
        v.valid=0;tick(&s,v,0,left_count+200,right_count+201);
        assert(s.left_command==GAP_SPEED && s.right_command==GAP_SPEED);
        left_count+=3738;right_count+=3738;
        tick(&s,v,0,left_count,right_count);assert(s.phase==PIVOT);
        assert(s.left_command==2752 && s.right_command==2910);
        for(int i=0;i<40;i++)rolling_left(&s,0,5);
        assert(s.yaw_goal==15000 && s.left_command==600 && s.right_command==4920);
        /* Final frame from the previous failed real turn. */
        s.heading_mdeg+=85836;v=stripe_image;v.near_x=29;v.far_x=30;
        left_count+=843;right_count+=14233;
        tick(&s,v,0,left_count,right_count);
        assert(s.phase==PIVOT && s.confirmations==1 && s.yaw_goal==15000);
        for(int i=0;i<24;i++)rolling_left(&s,13300,5);
        assert(s.yaw_goal==5300 && s.left_command>=600 && s.right_command-s.left_command==1526);
        tick(&s,v,0,left_count+10,right_count+10);left_count+=10;right_count+=10;
        assert(s.corners==corner+1 && s.phase==(corner==3?FINAL_LINE:STRAIGHT));
        /* A corner still in view immediately after handoff must not count twice. */
        v=stripe_image;v.elbow_y=v.side_y=66;
        tick(&s,v,0,left_count+50,right_count+50);tick(&s,v,0,left_count+90,right_count+90);
        assert(s.corners==corner+1 && s.phase!=APPROACH);
    }
    v=stripe_image;v.diode_y=54;
    for(int frame=0;frame<20;frame++)tick(&s,v,0,left_count+16000+10*frame,right_count+16000+10*frame);
    assert(s.phase==FINAL_LINE && s.left_command>=7998 && s.right_command>=7998);
    while(lap_odo(left_count,right_count)<s.finish_at-1600){left_count+=600;right_count+=632;}
    tick(&s,v,0,left_count,right_count);
    assert(s.phase==FINAL_LINE && s.left_command<2200 && s.left_command>0);
    tick(&s,v,0,left_count+1800,right_count+1900);
    assert(s.phase==PARKED && !s.left_command && !s.right_command && s.corners==4);
    printf("PASS four left corners, nonterminal diodes, far-edge width, rolling exit and finish: first=%d return=%d stop=%d counts\n",s.first_leg,s.return_leg,s.finish_at);
    for(int i=0;i<10;i++)tick(&s,stripe_image,1,8200,17700);
    assert(s.phase==PARKED && !s.left_command);
    enter_phase(&s,STRAIGHT,0,0);tick(&s,stripe_image,1,0,0);
    assert(s.phase==FAULT && s.fault==KEY_STOP && !s.right_command);
    enter_phase(&s,STRAIGHT,0,0);
    for(int i=0;i<4;i++)route_decide(&s,stripe_image,0,0,810,100,0,0,0);
    assert(s.phase==FAULT && s.fault==NO_CAMERA && !s.left_command);
    enter_phase(&s,STRAIGHT,0,0);route_decide(&s,stripe_image,1,0,690,100,0,0,0);
    assert(s.phase==FAULT && s.fault==VOLTAGE && !s.right_command);
    RouteControl crawl={0};enter_phase(&crawl,STRAIGHT,0,0);
    for(int i=0;i<22;i++)route_decide(&crawl,stripe_image,1,0,810,60,0,0,0);
    assert(crawl.phase==STRAIGHT);
    for(int i=0;i<17;i++)route_decide(&crawl,stripe_image,1,0,810,60,0,0,1);
    assert(crawl.fault==NO_PROGRESS);
    WheelLoop left={0},right={0};int ref_l=0,ref_r=0;
    assert(speed_update(&right,2100,0,4209,10,0,0,&ref_r)>0 && ref_r==2100);
    for(int i=0;i<6500;i++){

        speed_update(&left,2000,80,4002,10,0,0,&ref_l);
        speed_update(&right,2000,0,4209,10,0,0,&ref_r);
        assert(right.duty<=RUN_DUTY_LIMIT);
    }
    assert(right.duty==RUN_DUTY_LIMIT && right.duty>left.duty && right.stall_ms>700);
    assert(speed_update(&right,0,0,4209,10,0,0,&ref_r)==0 && !ref_r);
    enter_phase(&s,PIVOT,0,0);s.heading_mdeg=s.pivot_start_mdeg+78000;
    tick(&s,stripe_image,0,500,15501);assert(s.fault==DISTANCE);
    WheelLoop pair[]={left,left};int turning[]={1000,2400};
    pair[0].speed=1000;pair[1].speed=2400;
    assert(!wheel_balance(pair,turning));
    pair[1].speed=0;assert(wheel_balance(pair,turning)==-6);
    pair[1].speed=5500;assert(wheel_balance(pair,turning)==6);
    turning[0]=-1000;assert(!wheel_balance(pair,turning));
    /* Bound each independent dimension of blind travel, even with very fast
       image callbacks; a good field can resume tracking within the bounds. */
    for(int mode=0;mode<5;mode++){
        RouteControl bridge={0};enter_phase(&bridge,STRAIGHT,0,0);
        tick(&bridge,stripe_image,0,1000,1000);
        bridge.heading_mdeg=mode==1?18100:2300;
        int counts=mode==2?11000:1200;
        int dt=mode==3?391:108;
        route_decide(&bridge,stripe_image,0,0,810,dt,counts,counts,1);
        if(mode>=1 && mode<=3){assert(bridge.fault==NO_CAMERA);continue;}
        assert(bridge.left_command && bridge.right_command && bridge.yaw_goal<0);
        if(mode==0){
            RouteView pair={3,58,57,-1,-1,-1,160,10};
            tick(&bridge,pair,0,1400,1400);
            assert(!bridge.misses && !bridge.fault && bridge.left_command>bridge.right_command);
        }else{
            for(int j=0;j<7;j++)route_decide(&bridge,stripe_image,0,0,810,60,counts,counts,1);
            assert(bridge.fault==NO_CAMERA);
        }
    }
    for(int side=-1;side<=1;side+=2){
        RouteControl offset={0};enter_phase(&offset,STRAIGHT,0,0);
        RouteView v=stripe_image;v.near_x+=6*side;v.far_x+=6*side;
        for(int j=1;j<=16;j++)tick(&offset,v,0,200*j,210*j);
        assert(side*offset.trim_cdps<0 && magnitude_i(offset.trim_cdps)<=800);
        assert(side*(offset.left_command-offset.right_command)>0);
        for(int j=17;j<=40;j++)tick(&offset,stripe_image,0,200*j,210*j);
        assert(offset.trim_cdps==0 && magnitude_i(offset.left_command-offset.right_command)<2);
    }
    RouteControl arc={0};enter_phase(&arc,PIVOT,0,0);
    arc.heading_mdeg=35000;arc.arc_margin=500;
    for(int j=0;j<50;j++)rolling_left(&arc,8000,5);
    printf("Stable middle arc at 35 deg: left %d right %d mrps, target %d cdps\n",
           arc.left_command,arc.right_command,arc.yaw_goal);
    assert(arc.yaw_goal==(92000-35000-5600)/4 && arc.right_command>arc.left_command && arc.left_command>=600);
    puts("PASS: boot key, straight-through branch, steering sign, camera loss, voltage, wrong turn distance and load limits");
}
