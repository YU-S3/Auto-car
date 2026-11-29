#include "vision.h"
#include "contours.h"
#include "feature_api.h"
#include "icon_templates.inc"
#include "far_guide.h"
#include "gap_guide.h"
#include "target_shape.h"
#include "long_stem.h"
#include "upper_fit.h"
#ifdef FEATURE_TARGET
#include "control.h"
#endif

/* Two independent DMA fields must support the same path, regardless of
   whether an older odometry reference is still available. */
static int current_pair(const Pixel *first,const Pixel *second,RouteView *v,void (*service)(void)){
    if(v->elbow_y>=0 || (v->valid==1 && v->support>=35))return 0;
    Stem a,b;
    int nx,fx,proof=0;
    if(through_stem(first,*v,&a,service))proof=7;
    else if(v->side_y<0 && v->threshold<256){
        nx=narrow_centre(first+106*WIDTH,v->threshold,48,WIDTH);
        fx=narrow_centre(first+24*WIDTH,v->threshold,48,WIDTH);
        if(nx>=0 && fx>=0 && magnitude_i(nx-fx)<=12 &&
           interrupted_guide(first,v->threshold,nx,fx,&nx,&fx,service))proof=5;
    }
    RouteView other=route_view_serviced(second,service);
    if(other.elbow_y>=0)return 0;
    if(!proof){
        if(v->valid)return v->valid==2?matched_upper_fit(first,second,v,other,service):0;
        int ax[UPPER_SAMPLES],bx[UPPER_SAMPLES];
        upper_columns(first,v->threshold,ax,service);
        upper_columns(second,other.threshold,bx,service);
        for(int start=0;start<=UPPER_SHIFTS;start++){
            if(!upper_stem(first,v->threshold,ax,start) ||
               !upper_stem(second,other.threshold,bx,start))continue;
            int sum=0,common=0;
            for(int i=start;i<start+UPPER_ROWS;i++){
                if(ax[i]<0 || bx[i]<0)continue;
                if(magnitude_i(ax[i]-bx[i])>2){common=0;break;}
                sum+=ax[i]+bx[i];common++;
            }
            if(common<UPPER_ROWS-1)continue;
            v->valid=4;v->far_x=(sum+common)/(2*common);
            v->near_x=other.valid==1 && magnitude_i(other.near_x-v->far_x)<=10?
                      other.near_x:v->far_x;
            return 8;
        }
        return matched_upper_fit(first,second,v,other,service);
    }
    if(proof==7){
        if(!through_stem(second,other,&b,service))return 0;
        int common=0;
        for(int i=0;i<ROWS;i++)if(a.x[i]>=0 && b.x[i]>=0){
            if(magnitude_i(a.x[i]-b.x[i])>3)return 0;
            common++;
        }
        if(common<ROWS-2)return 0;
        nx=b.x[ROWS-1];fx=b.x[0];
    }else{
        int n,f;
        if(other.side_y>=0 || !interrupted_guide(second,other.threshold,nx,fx,&n,&f,service) ||
           magnitude_i(n-nx)>3 || magnitude_i(f-fx)>3)return 0;
        nx=n;fx=f;
    }
    v->valid=proof==7?3:2;v->near_x=nx;v->far_x=fx;
    return proof;
}

/* Returned evidence is computed before any steering decision. */
static int analyse_timed(const Pixel *im,RouteView *v,int edge_mode,int *icon,void (*service)(void),unsigned *icon_ticks){
    ScanRow rows[HEIGHT];
    *v=route_view_serviced(im,service);
    if(!icon && !edge_mode)return 0;
    scan_contours(im,v->threshold,rows,service);
    if(icon){
#ifdef FEATURE_TARGET
        const volatile unsigned *stm=(const volatile unsigned *)0xf0000010u;
        unsigned start=*stm;
#else
        (void)icon_ticks;
#endif
        *icon=icon_class(rows,templates,sizeof templates/sizeof *templates,service);
#ifdef FEATURE_TARGET
        if(icon_ticks)*icon_ticks=*stm-start;
#endif
        if(*icon==UNKNOWN_ICON || *icon==RESISTOR || *icon==NO_ICON){
            if(v->valid==1 && v->support>=48 && v->side_y<0 &&
               v->diode_y>=40 && v->diode_y<=85 && *icon!=RESISTOR)*icon=DIODE;
            else if(v->side_y>=40 || v->elbow_y>=40)*icon=NO_ICON;
        }
    }
    if((edge_mode&FIND_EXIT) && outgoing_guide(rows,v))return 1;
    return (edge_mode&FIND_COMPONENT)?component_rows(rows,v):0;
}
#ifndef FEATURE_TARGET
static int analyse(const Pixel *im,RouteView *v,int edge_mode,int *icon,void (*service)(void)){
    return analyse_timed(im,v,edge_mode,icon,service,0);
}
#else
/* The freestanding compiler may emit memset for the histogram. */
void *memset(void *dest,int c,unsigned size){
    volatile unsigned char *p=dest;while(size--)*p++=(unsigned char)c;return dest;
}
__attribute__((used,section(".feature_entry"))) const FeatureApi feature_ops={FEATURE_ABI,analyse_timed,FEATURE_EXTENSION,component_guide,recover_guide,shape_wheel_targets,current_pair,route_decide_timed};
#endif
