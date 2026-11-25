/* File input is a sequence of 96x120 fields; the encoder/time inputs are simulated. */
#include <stdio.h>
#include <string.h>
#include <assert.h>
#include "vision.h"
#include "control.h"

static RouteControl after_first_corner(void){
    RouteControl s={0};
    enter_phase(&s,STRAIGHT,0,0);
    s.corners=1;
    return s;
}

/* Reuse the real per-frame geometry and timing. The board retained encoder
   totals only at the stop; exercise several forward speeds between decisions. */
static void replay_first_entry(const char *decisions,RouteView stopped){
    assert(!stopped.valid && stopped.elbow_y==108 && stopped.support==5);
    for(int speed=2;speed<=8;speed+=3){
        RouteControl s={0};enter_phase(&s,STRAIGHT,0,0);
        FILE *f=fopen(decisions,"r");assert(f);
        char row[256];assert(fgets(row,sizeof row,f));
        unsigned previous=0;
        int left=0,right=0,first=0;
        while(fgets(row,sizeof row,f)){
            int call;unsigned stamp;
            RouteView v={.near_x=48,.far_x=48};
            assert(sscanf(row,"%d,%u,%d,%d,%d,%d,%d",&call,&stamp,&v.valid,&v.elbow_y,
                          &v.side_y,&v.diode_y,&v.support)==7);
            int dt=previous?(int)((stamp-previous+25000u)/50000u):60;
            previous=stamp;left+=4002*speed*dt/1000;right+=4209*speed*dt/1000;
            if(call==72)v=stopped;
            route_decide(&s,v,1,0,788,dt,left,right,1);
            if(call==67)assert(!s.preview_row && s.phase==STRAIGHT &&
                               s.left_command<=APPROACH_SPEED && s.right_command<=APPROACH_SPEED);
            if(!first && s.phase==APPROACH)first=call;
            if(call==69)assert(s.approach_count==4591 && s.left_command==GAP_SPEED);
            assert(!s.fault);
        }
        fclose(f);assert(first==69);
        printf("real calls 41-72; %d rev/s odometry input: first approach call %d, zero faults\n",speed,first);
    }
    RouteView hint={1,53,53,85,85,-1,168,26};
    RouteView through={1,52,52,-1,66,-1,168,45};
    RouteView blank={0,48,48,-1,-1,-1,168,0};
    for(int mode=0;mode<9;mode++){
        RouteControl s={0};enter_phase(&s,STRAIGHT,0,0);
        RouteView prior=hint,close=stopped;
        if(mode==1)prior.elbow_y=55;
        if(mode==2)close.diode_y=64;
        if(mode==3)close.elbow_y=86;
        if(mode!=4)route_decide(&s,prior,1,0,788,70,95000,95000,1);
        if(mode==5)route_decide(&s,through,1,0,788,55,95100,95100,1);
        route_decide(&s,close,mode!=6,0,788,mode==7?351:70,
                     mode==8?95000:95500,mode==8?95000:95500,1);
        assert((s.phase==APPROACH)==(mode==0));
        if(mode==0)assert(s.approach_count==2911 && !s.misses);
        else{
            for(int i=0;i<4;i++)route_decide(&s,blank,1,0,788,60,95500,95500,1);
            assert(s.phase==FAULT && s.fault==NO_LINE);
        }
    }
    RouteControl s={0};enter_phase(&s,STRAIGHT,0,0);
    route_decide(&s,hint,1,0,788,60,95000,95000,1);
    for(int i=0;i<6;i++)route_decide(&s,through,1,0,788,60,95100+i*100,95100+i*100,1);
    assert(s.phase==STRAIGHT && !s.preview_row);
    assert(s.left_command+s.right_command>2*APPROACH_SPEED);
    puts("PASS: original stop image confirms only with a recent strong first elbow; eight negative cases, four-field stop and cruise recovery");
}

static void replay_exit(RouteView last){
    /* Final frame, heading and wheel totals are latched. At the preceding
       frame only the view is known exactly; sweep plausible angle/difference. */
    assert(last.valid==1 && last.near_x==21 && last.far_x==32 && last.support==61);
    RouteView prior={1,17,27,-1,-1,-1,0,53};
    for(int angle=75000;angle<=84000;angle+=3000){
        for(int diff=12000;diff<=13200;diff+=300){
            RouteControl s={0};s.corners=1;enter_phase(&s,PIVOT,0,0);
            s.heading_mdeg=angle;s.yaw_goal=2800;s.arc_margin=500;
            route_decide(&s,prior,1,0,842,65,11000,11000+diff,1);
            assert(s.phase==PIVOT && s.confirmations==1);
            for(int i=0;i<12;i++)rolling_left(&s,4400,5);
            assert(s.yaw_goal==6890 && s.left_command>=650 && s.right_command>s.left_command);
            s.heading_mdeg=84587;
            route_decide(&s,last,1,0,840,112,11858,25299,1);
            assert(s.phase==STRAIGHT && s.corners==2 && !s.fault && s.right_command>s.left_command);
        }
    }
    for(int mode=0;mode<9;mode++){
        RouteControl s={0};enter_phase(&s,PIVOT,0,0);s.heading_mdeg=79500;
        RouteView first=prior,next=last;
        if(mode==0)first.valid=2;
        if(mode==1)first.support=44;
        if(mode==2)first.side_y=66;
        if(mode==3)first.diode_y=56;
        if(mode==4)first.far_x=45;
        if(mode==5)s.heading_mdeg=68000;
        route_decide(&s,first,1,0,842,70,11000,24000,1);
        if(mode<=5)assert(!s.confirmations);
        if(mode==6){next.near_x=70;next.far_x=66;}
        if(mode==7)route_decide(&s,prior,0,0,842,60,11001,24001,1);
        s.heading_mdeg=84587;
        route_decide(&s,next,1,0,840,112,11858,mode==8?27000:25299,1);
        assert(s.phase!=STRAIGHT && !s.corners);
        if(mode==6 || mode==8)assert(s.phase==FAULT && s.fault==DISTANCE);
    }
    printf("PASS: last image near=%d far=%d support=%d; 20 two-field replays exit at 84.587 deg and delta=13441; nine negative cases held\n",
           last.near_x,last.far_x,last.support);
}

int main(int argc,char **argv){
    if(argc!=3 && !(argc==4 && !strcmp(argv[1],"first-entry")))return 2;
    FILE *input=fopen(argv[2],"rb");
    if(!input)return 2;
    Pixel frame[WIDTH*HEIGHT];
    RouteControl s=after_first_corner();
    if(!strcmp(argv[1],"first-sweep"))s.corners=0;
    int n=0,approach=-1;
    while(fread(frame,1,sizeof frame,input)==sizeof frame){
        RouteView v=route_view(frame);
        if(argc==4){
            replay_first_entry(argv[3],v);
        }else if(!strcmp(argv[1],"exit")){
            replay_exit(v);
        }else if(!strcmp(argv[1],"stop")){
            /* The log retained the previous support and centre, but not the
               elbow and diode fields. Check both presence and absence of a cue. */
            if(v.valid || v.elbow_y<100)return 3;
            RouteView stem={1,50,50,-1,-1,-1,172,28};
            RouteView blank={0,48,48,-1,-1,-1,172,2};
            for(int mode=0;mode<6;mode++){
                RouteControl c=after_first_corner();
                int start=mode==4?15000:87000;
                RouteView hint=stem;
                if(mode==1)hint.support=61;
                if(mode==2)hint.diode_y=70;
                route_decide(&c,hint,1,0,800,70,start,start,1);
                if(mode!=4 && (c.left_command+c.right_command)/2>3000)return 4;
                if(mode==5){
                    hint.side_y=70;hint.support=61;
                    route_decide(&c,hint,1,0,800,60,start+100,start+100,1);
                }
                route_decide(&c,blank,1,0,800,65,start+400,start+401,1);
                route_decide(&c,v,1,0,800,mode==3?325:65,start+600,start+610,1);
                if((c.phase==APPROACH)!=(mode==0))return 5;
                if(mode==0 && (c.left_command!=GAP_SPEED || c.approach_count<=0))return 6;
            }
            printf("stop frame valid=%d support=%d close_arm_row=%d; confirmed with a fresh cue; all five negative cases held\n",v.valid,v.support,v.elbow_y);
        }else{
            /* Exercise lamps, branches and diodes inside the same distance
               window as the second bend. The window on its own cannot turn. */
            route_decide(&s,v,1,0,810,75,83000+450*n,85000+474*n,1);
            if(s.phase==APPROACH && approach<0)approach=n;
        }
        n++;
    }
    fclose(input);
    if(!n)return 7;
    if(!strcmp(argv[1],"sweep") || !strcmp(argv[1],"first-sweep"))printf("%d %d\n",approach,s.fault);
    return 0;
}
