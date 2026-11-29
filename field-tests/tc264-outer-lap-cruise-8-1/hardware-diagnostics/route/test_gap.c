/* Replay exactly the vision extension and wheel command limiter used on target. */
#include <stdio.h>
#include <stdlib.h>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
#include "features.c"
int main(int argc,char **argv){
    if(argc==2){
        int gl,gr,yaw,valid,near,far,support,dt,last[2]={0},hold=0;
        while(scanf("%d%d%d%d%d%d%d%d",&gl,&gr,&yaw,&valid,&near,&far,&support,&dt)==8){
            RouteView v={valid,near,far,-1,-1,-1,160,support};int goal[2]={gl,gr};
            shape_wheel_targets(goal,last,dt,1,v,yaw,&hold);
            printf("%d %d %d\n",goal[0],goal[1],hold);
            last[0]=goal[0];last[1]=goal[1];
        }
        return 0;
    }
    if(argc!=3 && argc!=4)return 2;
#ifdef _WIN32
    _setmode(_fileno(stdin),_O_BINARY);
#endif
    Pixel pixels[WIDTH*HEIGHT];
    while(fread(pixels,1,sizeof pixels,stdin)==sizeof pixels){
        RouteView v;int icon;analyse(pixels,&v,0,&icon,0);
        int old=v.valid;
        int proof=recover_guide(pixels,&v,atoi(argv[1]),atoi(argv[2]),argc==4,0);
        printf("%d %d %d %d %d\n",proof,v.near_x,v.far_x,old,v.elbow_y);
    }
    return ferror(stdin)?1:0;
}
