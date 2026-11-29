/* PC diagnostic only. Compare the installed straight-line detector with a
   bounded recovery path on retained 96 x 120 fields; stdout is one row/field. */
#include <stdio.h>
#include <stdlib.h>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
#include "features.c"
#include "far_guide.h"

int main(int argc,char **argv){
    if(argc!=3)return 2;
#ifdef _WIN32
    _setmode(_fileno(stdin),_O_BINARY);
#endif
    Pixel im[WIDTH*HEIGHT];
    while(fread(im,1,sizeof im,stdin)==sizeof im){
        RouteView v;int icon;
        analyse(im,&v,0,&icon,0);
        component_guide(im,&v,0);
        int near=-1,far=-1;
        int recovered=edge_recovery(im,v.threshold,atoi(argv[1]),atoi(argv[2]),&near,&far,0);
        printf("%d %d %d %d %d %d %d %d\n",v.valid,v.near_x,v.far_x,v.support,
            recovered,recovered?near:-1,recovered?far:-1,!v.valid && v.elbow_y<0 && recovered);
    }
    return ferror(stdin)?1:0;
}
