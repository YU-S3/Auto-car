/* Host-only candidate for a through-line above printed parallel bars.
   Use the installed C detector's threshold and junction hints. A candidate
   supplies geometry only; it does not choose a route or operate an actuator. */
#include <stdio.h>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
#include "vision.h"

#include "long_stem.h"

int main(void){
#ifdef _WIN32
    _setmode(_fileno(stdin),_O_BINARY);
#endif
    Pixel im[WIDTH*HEIGHT];
    while(fread(im,1,sizeof im,stdin)==sizeof im){
        RouteView v=route_view(im);Stem s={0};
        int proof=through_stem(im,v,&s,0);
        printf("%d %d %d %d %d %d",v.valid,v.near_x,v.far_x,v.support,v.threshold,proof);
        for(int j=0;j<ROWS;j++)printf(" %d",proof?s.x[j]:-1);
        putchar('\n');
    }
    return ferror(stdin)?1:0;
}
