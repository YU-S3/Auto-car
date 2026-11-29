/* Geometries that can fool a mid-row average or a single open box edge. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "vision.h"

static Pixel image[WIDTH*HEIGHT];
static void paint(int x0,int x1,int y0,int y1){
    for(int y=y0;y<=y1;y++)for(int x=x0;x<=x1;x++)image[y*WIDTH+x]=224;
}
int main(void){
    memset(image,32,sizeof image);
    paint(44,49,0,119);
    paint(0,47,70,76);
    RouteView v=route_view(image);
    assert(v.valid==1 && v.side_y>=70 && v.elbow_y<0);

    memset(image,32,sizeof image);
    paint(44,49,70,119);
    paint(0,47,70,76);
    v=route_view(image);
    assert(v.valid==1 && v.elbow_y>=70 && v.elbow_y<=76);
    /* A short piece of straight stem beyond a gap is positive evidence to
       keep looking ahead even with the top edge of the box dark. */
    paint(44,49,43,50);
    v=route_view(image);
    assert(v.side_y>=70 && v.elbow_y<0);

    memset(image,32,sizeof image);
    paint(39,44,0,119);
    for(int y=84;y<=110;y++){
        memset(image+y*WIDTH+39,32,6);
        paint(26,29,y,y);paint(54,57,y,y);
    }
    v=route_view(image);
    assert(v.valid && v.near_x>=40 && v.near_x<=43 && v.elbow_y<0);
    memset(image,32,sizeof image);
    paint(26,29,0,119);paint(54,57,0,119);
    v=route_view(image);
    assert(v.valid && v.near_x>=54 && v.near_x<=57);
    memset(image,0,sizeof image);
    assert(!route_view(image).valid);
    memset(image,255,sizeof image);
    assert(!route_view(image).valid);
    puts("PASS: through branch, left elbow, interrupted forward stem, paired component flanks, separate stripes, black and white frames");
}
