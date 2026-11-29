/* Replay recorded feedback through the cruise effort controller. Wheel speed
   is an input from the original run, so this predicts commands only. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "vision.h"
#include "wheel_speed.h"
int main(int argc,char **argv){
    int from_launch=argc==4 && strcmp(argv[3],"--from-launch")==0;
    if(argc!=3 && !from_launch)return 2;
    int ticks_per_ms=atoi(argv[2]);
    FILE *in=fopen(argv[1],"r");
    if(!in || ticks_per_ms<=0)return 2;
    char line[512];
    if(!fgets(line,sizeof line,in))return 2;
    WheelLoop w[2]={{0}};
    unsigned origin=0;
    int started=0,first=1,previous=0,prev_speed[2]={0},prev_goal[2]={0};
    puts("ms,speed_l_mrps,speed_r_mrps,old_l_permille,old_r_permille,replay_l_permille,replay_r_permille,trim_l_permille,stall_l_ms,stall_r_ms");
    while(fgets(line,sizeof line,in)){
        unsigned stamp;int speed[2],duty[2],goal[2],phase,misses,support;
        if(sscanf(line,"%u,%d,%d,%d,%d,%d,%d,%*d,%*d,%d,%*d,%d,%d",
                  &stamp,&speed[0],&speed[1],&duty[0],&duty[1],&goal[0],&goal[1],&phase,&misses,&support)!=10)return 3;
        if(first){origin=stamp;first=0;}
        int ms=(stamp-origin)/(unsigned)ticks_per_ms;
        if(!from_launch && ms<3700)continue; /* Already rolling after the 450 ms + 3 s launch. */
        if(phase!=1)break;
        if(!started){
            for(int i=0;i<2;i++){w[i].sign=1;w[i].duty=duty[i];w[i].sign_ms=1000;}
            started=1;
        }else{
            int span=ms-previous,trim=0;
            if(span<1 || span>150)return 4;
            int ticks=bound((span+WHEEL_PERIOD_MS/2)/WHEEL_PERIOD_MS,1,40);
            for(int k=1;k<=ticks;k++){
                int dt=span*k/ticks-span*(k-1)/ticks,target[2],ref;
                for(int i=0;i<2;i++){
                    w[i].speed=prev_speed[i]+(speed[i]-prev_speed[i])*k/ticks;
                    target[i]=prev_goal[i]+(goal[i]-prev_goal[i])*k/ticks;
                }
                trim=wheel_balance(w,target);
                for(int i=0;i<2;i++){
                    int breakaway=!misses && support>=20?(i?RIGHT_BREAKAWAY:LEFT_BREAKAWAY):0;
                    wheel_effort(&w[i],target[i],dt,i?-trim:trim,breakaway,&ref);
                }
            }
            printf("%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",ms,speed[0],speed[1],duty[0],duty[1],
                   w[0].duty,w[1].duty,trim,w[0].stall_ms,w[1].stall_ms);
            if(w[0].stall_ms>700 || w[1].stall_ms>700)break;
        }
        previous=ms;
        for(int i=0;i<2;i++){prev_speed[i]=speed[i];prev_goal[i]=goal[i];}
    }
    fclose(in);return started?0:5;
}
