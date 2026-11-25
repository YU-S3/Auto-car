#include <stdio.h>
#include "vision.h"
#include "field.h"
int main(int argc,char **argv){
    Pixel raw[30000],frame[WIDTH*HEIGHT];
    FILE *f=argc==2?fopen(argv[1],"rb"):NULL;
    if(!f)return 2;
    size_t n=fread(raw,1,sizeof(raw),f);fclose(f);
    if(!unpack_pixels(raw,raw+n,frame)){puts("incomplete");return 0;}
    RouteView v=route_view(frame);
    printf("%d %d %d %d %d %d\n",v.valid,v.near_x,v.far_x,v.elbow_y,v.side_y,v.diode_y);
    return 0;
}
