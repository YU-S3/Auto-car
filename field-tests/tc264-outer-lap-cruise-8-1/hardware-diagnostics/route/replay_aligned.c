/* PC replay of the November 27 static alignment and battery-symbol stop. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
#include "features.c"
#include "control.h"

static void aligned(void){
    RouteControl s={0};
    enter_phase(&s,STRAIGHT,0,0);
    RouteView v={1,45,45,-1,-1,-1,156,61};
    int n=0;
    while(scanf("%d%d%d",&v.near_x,&v.far_x,&v.support)==3){
        route_decide_timed(&s,v,1,0,820,80,n*820,n*862,0,0);
        assert(s.phase==STRAIGHT && !s.fault && !s.yaw_goal && !s.trim_cdps);
        assert(s.left_command==8000 && s.right_command==8000);
        n++;
    }
    assert(n==113);
    printf("%d measured views: zero yaw, zero integral trim, both goals 8.00 rev/s\n",n);
}

/* Only the two terminal images, last accepted position/heading, and camera
   decisions survive on the board. The earlier image sequence is not stored. */
static void third_stop(RouteControl s,RouteView v,int proof,const int anchor[4],int odo){
    const unsigned last=2903910415u,stop=2925252252u,ms=50000u;
    int age=(stop-(unsigned)anchor[0])/ms;
    assert(proof==8 && v.valid==4 && v.far_x==46 && odo-anchor[1]==11617);
    assert(odo-s.guide_distance==429 && age==1395);
    s.phase=STRAIGHT;s.fault=0;s.misses--;
    assert(!upper_guide_in_range(&s,v,proof,anchor[1],anchor[3],age,odo,376));
    /* Decision 535 was paired_upper_line. The wheel trace sampled x=47;
       use decision timestamps (~427 ms apart) as a proxy for capture times. */
    UpperHistory retained={last,s.guide_distance,47,s.guide_heading,2,0};
    UpperHistory h=retained;
    assert(accept_upper_pair(&h,&s,v,proof,anchor[1],anchor[2],anchor[3],age,odo,376,stop,ms,s.heading_mdeg));
    assert(h.renewals==1 && h.samples==2);
    assert(!accept_upper_pair(&h,&s,v,proof,anchor[1],49,49,age,odo,0,stop,ms,s.heading_mdeg));
    route_decide_timed(&s,v,1,0,809,120,s.last_left,s.last_right,0,376);
    assert(s.phase==STRAIGHT && s.corners==3 && !s.fault && !s.misses && s.left_command>0 && s.right_command>0);
    printf("third battery x=%d, old reference %d ms rejected; new paired reference %u ms, +429 counts, L/R=%d/%d mrps, fault=%d\n",
        v.far_x,age,(stop-last)/ms,s.left_command,s.right_command,s.fault);

    /* Independent boundary cases. No predicted sample can renew the chain. */
    for(int i=0;i<10;i++){
        h=retained; RouteView sample=v; int position=odo,yaw=s.heading_mdeg,kind=proof,near=49,far=49;
        unsigned t=stop;
        switch(i){
        case 0:t=last+501*ms;break;
        case 1:position=h.odo-1;break;
        case 2:yaw=h.heading+8001;break;
        case 3:h.samples=1;break;
        case 4:sample.far_x=h.far_x+9;break;
        case 5:sample.valid=0;kind=0;break;
        case 6:sample.elbow_y=74;break;
        case 7:position=anchor[1]+6*4209+1;h.odo=position-100;break;
        case 8:near=20;far=35;sample.far_x=h.far_x=58;break;
        case 9:sample.side_y=70;break;
        }
        assert(!accept_upper_pair(&h,&s,sample,kind,anchor[1],near,far,age,position,376,t,ms,yaw));
        assert(!h.renewals && h.tick==last);
    }
    /* Construct an acquisition, a wrap of the hardware timer, and a sequence
       spanning the old age and travel limits. Use production gate every time. */
    h=(UpperHistory){0};unsigned t=0xfff00000u;
    for(int i=0;i<=22;i++){
        assert(accept_upper_pair(&h,&s,v,proof,0,49,49,i*100,i*1000,90,t,ms,s.heading_mdeg));
        t+=100*ms;
    }
    assert(h.renewals && h.samples==2);
    RouteView blank={0,48,48,-1,-1,-1,0,0};
    route_decide_timed(&s,blank,1,0,809,400,s.last_left,s.last_right,0,400);
    assert(s.fault==NO_LINE && !s.left_command && !s.right_command);
}

int main(int argc,char **argv){
    if(argc==2 && !strcmp(argv[1],"aligned")){aligned();return 0;}
#ifdef _WIN32
    _setmode(_fileno(stdin),_O_BINARY);
#endif
    unsigned char state[256];
    Pixel a[WIDTH*HEIGHT],b[WIDTH*HEIGHT];
    assert(fread(state,1,sizeof state,stdin)==sizeof state);
    assert(fread(a,1,sizeof a,stdin)==sizeof a && fread(b,1,sizeof b,stdin)==sizeof b);
    RouteControl s;
    memcpy(&s,state+64,sizeof s);
    int second=argc==2 && !strcmp(argv[1],"second-stop");
    int third=argc==2 && !strcmp(argv[1],"third-stop");
    assert(s.phase==FAULT && s.fault==NO_LINE && s.misses==(second?2:4) && s.corners==3);
    int odo=lap_odo(s.last_left,s.last_right);
    int history[4];memcpy(history,state+0xe0,sizeof history);
    RouteView v=route_view(a);
    assert(!v.valid && v.support==((second || third)?1:18));
    int proof=current_pair(a,b,&v,0);
    if(third){third_stop(s,v,proof,history,odo);return 0;}
    assert(proof==(second?9:8) && v.valid==4 && v.far_x==(second?44:54));
    assert(odo-history[1]==(second?10446:11629) && odo-s.guide_distance==(second?5295:3489));
    /* Restore the previous logged phase/miss count. The measured decision used
       613 ms since the full anchor and about 380 ms since fresh_view. */
    s.phase=STRAIGHT;s.fault=0;s.misses--;
    int age=second?191:380,anchor_age=second?317:613;
    assert(upper_guide_in_range(&s,v,proof,history[1],history[3],anchor_age,odo,age));
    assert(!upper_guide_in_range(&s,v,proof,history[1],history[3],anchor_age,odo,501));
    assert(!upper_guide_in_range(&s,v,proof,history[1],history[3],1101,odo,age));
    assert(!upper_guide_in_range(&s,v,proof,history[1],history[3]+24,anchor_age,odo,age));
    assert(!upper_guide_in_range(&s,v,proof,history[1],history[3],anchor_age,odo+4210,age));
    if(second)assert(!upper_guide_in_range(&s,v,8,history[1],history[3],anchor_age,odo,age));
    RouteControl yaw=s;yaw.heading_mdeg=yaw.guide_heading+8100;
    assert(!upper_guide_in_range(&yaw,v,proof,history[1],history[3],anchor_age,odo,age));
    route_decide_timed(&s,v,1,0,second?785:766,second?126:110,s.last_left,s.last_right,0,age);
    assert(s.phase==STRAIGHT && !s.fault && !s.misses && !s.partial_ms);
    assert(s.left_command>0 && s.right_command>0 && s.corners==3);
    printf("recovered battery at x=%d; phase=%d fault=%d corners=%d L/R=%d/%d mrps\n",
           v.far_x,s.phase,s.fault,s.corners,s.left_command,s.right_command);
    return 0;
}
