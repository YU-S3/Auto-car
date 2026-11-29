#include <stdio.h>
#include "vision.h"
#include "control.h"
int main(int argc,char **argv){
 if(argc!=2)return 2;
 FILE *f=fopen(argv[1],"rb"); Pixel im[WIDTH*HEIGHT];
 if(!f || fread(im,1,sizeof im,f)!=sizeof im)return 2;
 RouteView r=route_view(im);
 printf("%d %d %d %d %d %d %d %d %d\n",r.valid,r.near_x,r.far_x,r.elbow_y,r.side_y,r.diode_y,r.threshold,r.support,outer_corner(r));
 fclose(f);return 0;
}
