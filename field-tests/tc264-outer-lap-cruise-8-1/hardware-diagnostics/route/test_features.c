#include <stdio.h>
#include <assert.h>
#include <string.h>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
#include "features.c"
#include "far_guide.h"
#include "control.h"
#include "icon_log.h"

static void check_exit(Pixel *im){
    RouteView v,original=route_view(im);
    int kind;
    assert(!original.valid && original.support==42);
    int proof=analyse(im,&v,1,&kind,0);
    printf("retained field: contours=%d near=%d far=%d support=%d icon=%d\n",proof,v.near_x,v.far_x,v.support,kind);
    assert(proof && v.valid && v.near_x<20 && v.far_x<30);
    for(int mode=0;mode<8;mode++){
        RouteControl s={0};enter_phase(&s,PIVOT,107234,107971);
        s.heading_mdeg=88000;s.paired_edges=1;
        RouteView preceding=v;preceding.near_x-=2;preceding.far_x--;
        // Previous pixels were not retained. Disturb the measured end geometry.
        route_decide(&s,preceding,mode!=1,0,800,70,114100,127971,1);
        s.heading_mdeg=mode==2?112001:92461;
        s.paired_edges=proof;
        RouteView last=v;if(mode==3){last.near_x+=29;last.far_x+=29;}
        if(mode==4){last.side_y=20;last.diode_y=22;}
        route_decide(&s,last,1,0,mode==7?711:800,61,114803,mode==5?132000:129182,1);
        if(mode==1){assert(s.phase==PIVOT && s.confirmations==1);
            route_decide(&s,last,0,0,800,70,114900,130000,1);
            assert(!s.corners);}
        else if(mode==0 || mode==4 || mode==6)assert(s.phase==STRAIGHT && s.corners==1);
        else assert(s.phase==FAULT);
    }
    ScanRow rows[HEIGHT];scan_contours(im,v.threshold,rows,0);
    for(int y=72;y<80;y++)rows[y].runs=0;
    assert(!outgoing_guide(rows,&v));
    for(int y=0;y<HEIGHT;y++)rows[y]=(ScanRow){18,48,12,2};
    assert(!outgoing_guide(rows,&v));
    IconLog log={0};
    for(int i=0;i<12;i++)observe_icon(&log,LAMP,1,i*450,i);
    assert(log.events==1 && log.counts[LAMP]==1);
    for(int i=12;i<16;i++)observe_icon(&log,0,1,i*450,i);
    observe_icon(&log,DIODE,1,8000,17);observe_icon(&log,DIODE,1,8500,18);
    assert(log.events==2 && log.counts[DIODE]==1);
    puts("PASS measured final geometry, perturbed two-field sequences, hard limits, gap/parallel negatives and event de-duplication");
}

static void check_third(const Pixel *primary,const Pixel *next){
    int kind;
    RouteView original;
    assert(!analyse(primary,&original,1,&kind,0));
    assert(original.near_x==31 && original.far_x==44);
    for(int mode=0;mode<9;mode++){
        RouteControl s={0};
        enter_phase(&s,PIVOT,452318,493654);s.corners=2;s.yaw_goal=2800;
        s.heading_mdeg=mode==5?112001:mode==8?77000:89163;
        RouteView v=original,other={0};
        if(mode!=0){
            s.paired_edges=component_guide(primary,&v,0);assert(s.paired_edges==OBJECT_GUIDE);
            other.threshold=adaptive_cut(next);assert(component_guide(next,&other,0)==OBJECT_GUIDE);
            if(mode==4)other.far_x+=14;
            if(mode!=3){
                if(agree_on_guide(v,other))s.paired_edges=MATCHING_FIELDS;
                else {v.valid=0;s.paired_edges=0;}
            }
        }
        route_decide(&s,v,1,mode==7,mode==2?719:781,73,455960,mode==6?514000:511014,1);
        if(mode==1){assert(s.phase==STRAIGHT && s.corners==3 && !s.fault && s.left_command>0 && s.right_command>0);
            printf("third turn: old near/far %d/%d; two VSYNC fields %d/%d and %d/%d; corners=%d, phase=%d, wheel targets=%d/%d mrps\n",
                original.near_x,original.far_x,v.near_x,v.far_x,other.near_x,other.far_x,s.corners,s.phase,s.left_command,s.right_command);}
        else if(mode==3 || mode==8)assert(s.phase==PIVOT && s.confirmations==1 && s.corners==2);
        else{
            int fault=mode==2?VOLTAGE:mode==5?TURN_LIMIT:mode==7?KEY_STOP:DISTANCE;
            assert(s.phase==FAULT && s.fault==fault && s.corners==2 && !s.left_command && !s.right_command);
        }
    }
}
int main(int argc,char **argv){
#ifdef _WIN32
    _setmode(_fileno(stdin),_O_BINARY);
#endif
    Pixel im[WIDTH*HEIGHT];
    while(fread(im,1,sizeof im,stdin)==sizeof im){
        if(argc==2 && !strcmp(argv[1],"exit"))check_exit(im);
        else if(argc==2 && !strcmp(argv[1],"upper-stop")){
            Pixel next[WIDTH*HEIGHT],bad[WIDTH*HEIGHT];
            assert(fread(next,1,sizeof next,stdin)==sizeof next);
            RouteView last=route_view(im);
            assert(!last.valid && last.support==21);
            assert(current_pair(im,next,&last,0)==8 && last.valid==4);
            assert(last.near_x==38 && magnitude_i(last.far_x-37)<=1);
            for(int mode=0;mode<4;mode++){
                memcpy(bad,next,sizeof bad);
                for(int y=10;y<=64;y++)for(int x=0;x<WIDTH;x++){
                    if(mode==0)bad[y*WIDTH+x]=22;
                    if(mode==1 && x>=70 && x<=75)bad[y*WIDTH+x]=255;
                    if(mode==2 && y>=28 && y<=36)bad[y*WIDTH+x]=255;
                    if(mode==3)bad[y*WIDTH+x]=next[y*WIDTH+WIDTH-1-x];
                }
                RouteView v=route_view(im);
                assert(!current_pair(im,bad,&v,0));
            }
            RouteControl s={0};enter_phase(&s,STRAIGHT,104286,122668);s.corners=1;
            RouteView prior={1,38,37,-1,109,107,172,21},weak={0,48,48,-1,-1,-1,172,21};
            route_decide_timed(&s,prior,1,0,831,87,128600,149900,0,0);
            int age[]={77,182,262,346};
            for(int i=0;i<4;i++){
                route_decide_timed(&s,i==3?last:weak,i!=0,0,831,85,128620+i*20,149920+i*20,0,age[i]);
                assert(!s.fault && s.phase==STRAIGHT && s.left_command && s.right_command);
            }
            assert(!s.misses && s.corners==1 && s.left_command+s.right_command==2*STRAIGHT_SPEED);
            printf("PASS Nov 27 real fields: upper pair near/far %d/%d, four negatives rejected; calls 332-335 timed replay in STRAIGHT, goals %d/%d mrps\n",last.near_x,last.far_x,s.left_command,s.right_command);
        }
        else if(argc==2 && !strcmp(argv[1],"stop-sequence")){
            Pixel next[WIDTH*HEIGHT];assert(fread(next,1,sizeof next,stdin)==sizeof next);
            RouteView last;int icon;
            assert(!analyse(im,&last,0,&icon,0) && !component_guide(im,&last,0) && !last.valid);
            assert(current_pair(im,next,&last,0)==7 && last.valid==3);
            for(int obliterate=0;obliterate<=1;obliterate++){
                RouteControl s={0};enter_phase(&s,STRAIGHT,0,0);s.corners=2;
                RouteView prior={1,29,29,-1,-1,-1,156,26};
                route_decide(&s,prior,1,0,769,94,10000,10500,0);
                const int dt[]={108,72,76,78},support[]={17,19,10,10};
                for(int i=0;i<4;i++){
                    RouteView weak={0,27,27,-1,-1,-1,156,support[i]};
                    RouteView v=(i==3 && !obliterate)?last:weak;
                    route_decide(&s,v,1,0,769,dt[i],10020+15*i,10520+16*i,0);
                    if(i<3)assert(s.phase==STRAIGHT && s.left_command && s.right_command);
                }
                if(obliterate){
                    RouteView empty={0};
                    assert(!s.fault && s.left_command && s.right_command);
                    route_decide(&s,empty,1,0,769,70,10100,10600,0);
                    assert(s.fault==NO_LINE && !s.left_command && !s.right_command);
                }
                else {
                    assert(!s.fault && s.phase==STRAIGHT && !s.misses && s.left_command>s.right_command);
                    printf("Recovered fields %d/%d, evidence %d, left/right request %d/%d mrps\n",
                           last.near_x,last.far_x,last.valid,s.left_command,s.right_command);
                }
            }
        }
        else if(argc==2 && !strcmp(argv[1],"pair")){
            Pixel next[WIDTH*HEIGHT];assert(fread(next,1,sizeof next,stdin)==sizeof next);
            RouteView v=route_view(im);int proof=current_pair(im,next,&v,0);
            printf("%d %d %d %d\n",proof,v.valid,v.near_x,v.far_x);
        }
        else if(argc==2 && !strcmp(argv[1],"third")){
            Pixel next[WIDTH*HEIGHT];assert(fread(next,1,sizeof next,stdin)==sizeof next);check_third(im,next);
        }
        else {int kind;RouteView v;int proof=analyse(im,&v,1,&kind,0);
            if(argc==2 && !strcmp(argv[1],"far") && !proof)proof=component_guide(im,&v,0);
            printf("%d %d %d %d %d\n",kind,proof,v.near_x,v.far_x,v.support);}
    }
    return 0;
}

