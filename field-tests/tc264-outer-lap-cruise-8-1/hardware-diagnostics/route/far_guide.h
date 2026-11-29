#ifndef ROUTE_FAR_GUIDE_H
#define ROUTE_FAR_GUIDE_H
/* One near object may hide both edges of the line. Trace its envelope up to
   the narrow stem and require that stem to continue into the far field. */
#include "contours.h"

static __attribute__((noinline,noclone)) int component_rows(const ScanRow *rows,RouteView *v){
    int axis=-1,near_sum=0,near_count=0,split=0,body=0,shoulder=0,widest=0;
    int y=116;
    for(;y>=22;y-=2){
        ScanRow r=rows[y];
        int width=r.right-r.left+1,centre=(r.left+r.right)/2;
        int broad=r.left>0 && r.right<WIDTH-1 && width>=14 && width<=66 &&
                  r.runs && r.runs<=5 && (axis<0 || magnitude_i(centre-axis)<=4);
        if(!broad){
            if(body)break;
            if(y<=88)return 0;
            continue;
        }
        axis=centre;body++;
        if(width>widest)widest=width;
        if(y>=84){near_sum+=axis;near_count++;}
        if(r.runs>=2 && width-r.ink>=4)split++;
        shoulder=width;
    }
    /* Two parallel unrelated stripes lack a narrowing shoulder and a single
       continuous stem. Reject contours clipped by the edge of the image. */
    if(near_count<5 || body<10 || split<4 || shoulder>widest-8)return 0;
    int stem=0,far_sum=0,far_count=0,gap=0;
    for(;y>=6;y-=2){
        ScanRow r=rows[y];
        int centre=(r.left+r.right)/2;
        if(single_guide(r) && r.ink<=13 && magnitude_i(centre-axis)<=3+gap){
            axis=centre;stem++;gap=0;
            if(y<=32){far_sum+=axis;far_count++;}
        }else if(++gap>(stem?3:1))return 0;
    }
    if(stem<12 || far_count<8)return 0;
    int near_x=near_sum/near_count,far_x=far_sum/far_count;
    if(magnitude_i(near_x-far_x)>12)return 0;
    v->near_x=near_x;v->far_x=far_x;v->valid=1;v->elbow_y=-1;
    return OBJECT_GUIDE;
}
static int component_guide(const Pixel *im,RouteView *v,void (*service)(void)){
    ScanRow rows[HEIGHT];
    scan_contours(im,v->threshold,rows,service);
    return component_rows(rows,v);
}
static int agree_on_guide(RouteView a,RouteView b){
    return magnitude_i(a.near_x-b.near_x)<=5 && magnitude_i(a.far_x-b.far_x)<=5;
}

#endif
