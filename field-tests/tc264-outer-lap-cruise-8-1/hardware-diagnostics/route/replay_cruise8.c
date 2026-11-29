/* Offline regression using the logged first straight, plus individual camera
   fields. Inputs are fixed; setpoints from this replay are not wheel speeds. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
#include "features.c"
#include "control.h"

int main(int argc,char **argv){
    if(argc!=2)return 2;
    if(!strcmp(argv[1],"finish")){
#ifdef _WIN32
        _setmode(_fileno(stdin),_O_BINARY);
#endif
        unsigned char raw[256]; RouteControl s;
        if(fread(raw,1,sizeof raw,stdin)!=sizeof raw)return 3;
        memcpy(&s,raw+64,sizeof s);
        int odo=lap_odo(s.last_left,s.last_right);
        assert(s.phase==FAULT && s.fault==NO_LINE && s.corners==4 && s.guide_distance-odo==13);
        s.phase=FINAL_LINE;s.fault=0;s.misses=0;s.left_command=89;s.right_command=66;
        RouteView blank={0,48,48,-1,-1,-1,172,2};
        assert(!guide_limit(&s,121,odo));
        assert(guide_limit(&s,121,s.guide_distance-43)==3);
        route_decide_timed(&s,blank,1,0,769,92,s.last_left,s.last_right,0,121);
        assert(s.phase==FINAL_LINE && !s.fault && s.left_command && s.right_command);
        route_decide_timed(&s,blank,1,0,769,400,s.last_left,s.last_right,0,521);
        assert(s.fault==NO_LINE && !s.left_command && !s.right_command);
        return 0;
    }
    RouteControl s={0};enter_phase(&s,STRAIGHT,0,0);
    if(!strcmp(argv[1],"symbols")){
        int elapsed=0;
        for(int mode=1;mode<=6;mode++){
            if(mode==2)continue;
            int last[2]={8000,8000},hold=300;
            RouteView v={mode,45,45,-1,-1,76,160,mode==1?42:2};
            for(int i=0;i<100;i++){
                steering(&s,v);
                int goal[2]={s.left_command,s.right_command};
                shape_wheel_targets(goal,last,5,1,v,(i%2?10200:-10200),&hold);
                assert(goal[0]==8000 && goal[1]==8000);
                elapsed+=5;
            }
        }
        RouteView partial={2,45,45,-1,-1,-1,160,12};
        steering(&s,partial);assert(s.left_command<=APPROACH_SPEED);
        printf("confirmed centred guides maintained 8.000 rev/s across %d simulated milliseconds\n",elapsed);
        return 0;
    }
    if(strcmp(argv[1],"launch"))return 2;
    int ms,nx,fx,support,yaw,fan,last[2]={0},hold=0,prior_ms=0;
    while(scanf("%d%d%d%d%d%d",&ms,&nx,&fx,&support,&yaw,&fan)==6){
        RouteView v={1,nx,fx,-1,-1,-1,160,support};
        steering(&s,v);
        int span=ms-prior_ms;
        for(int t=0;t<span;t+=5){
            int goal[2]={s.left_command,s.right_command};
            int dt=bound(span-t,1,5);
            if(fan<350)goal[0]=goal[1]=0;
            shape_wheel_targets(goal,last,dt,1,v,yaw,&hold);
            last[0]=goal[0];last[1]=goal[1];
        }
        printf("%d,%d,%d\n",ms,last[0],last[1]);prior_ms=ms;
    }
    return 0;
}
