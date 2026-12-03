/* Offline replay of f7577ea. Run with the two latched raw images in time order. */
#include <stdio.h>
#include <stdlib.h>
#include <assert.h>
#include "vision.c"
#include "route_plan.c"

static void replay_frame(const char *path){
    Pixel im[WIDTH*HEIGHT]; int th[3];
    FILE *f=fopen(path,"rb");assert(f&&fread(im,1,sizeof im,f)==sizeof im);fclose(f);
    int t=vision_frame_thresholds(im,th);
    RouteView view=vision_route_thresholds(im,0,th,t,0);
    JunctionView j=vision_junction_thresholds(im,&view,th,PHOTO_PREVIEW_ROW,0);
    ExitStripe full=fit_exit_stripe(im,0,0,th,1);
    int xf=0,xn=0,sup=0;
    int fit=vision_fit_centerline_opts(im,th,0,&xn,&xf,&sup,0);
    printf("%s cuts=%d/%d/%d global=%d view=%d support=%d junction=%d; ordinary_fit_mode=%d fit_near/far=%d/%d fit_support=%d; independent_far=%d far_x=%d near_support=%d\n",path,th[0],th[1],th[2],t,view.valid,view.support,j.detected,fit,xn,xf,sup,full.far_support,full.far_x,full.near_support);
    for(int y=12;y<=100;y+=8){
        int xx=-1,wt=classify_row_point(im+y*WIDTH,y,vision_row_threshold(th,y),0,0,WIDTH-1,24,&xx);
        printf(" y=%d cut=%d clean_wt=%d x=%d bright_runs=",y,vision_row_threshold(th,y),wt,xx);
        for(int x=0;x<WIDTH;){if(im[y*WIDTH+x]<vision_row_threshold(th,y)){x++;continue;}
            int x0=x;while(x<WIDTH&&im[y*WIDTH+x]>=vision_row_threshold(th,y))x++;
            if(x-x0>=1)printf("%d..%d ",x0,x-1);
        }
        puts("");
    }
}

static RoutePlanState locked_tee(void){
    RoutePlanState s; route_plan_init(&s,MYGO_NUMBERED_PHOTO_PLAN,MYGO_NUMBERED_PHOTO_STEP_COUNT,0,0);
    s.step_idx=1;s.photo.phase=PHOTO_APPROACH;s.photo.straight_locked=1;s.photo.completed_turns=1;
    s.photo.corner_frames=2;s.photo.corner_strong=1;s.photo.corner_odo=164965;s.photo.corner_error_mm=25;
    s.photo.reference_heading_mdeg=90000;
    /* Entry overwritten by the fault. Start inside the independent 180 mm/650 ms bounds. */
    s.photo.phase_start_ms=7750;s.photo.phase_start_odo=164965-mygo_mm_to_counts(120);
    return s;
}

int main(int argc,char**argv){
    assert(argc==3);replay_frame(argv[1]);replay_frame(argv[2]);
    int odo,heading;FILE *f=fopen("handoff-input.txt","r");assert(f&&fscanf(f,"%d%d",&odo,&heading)==2);fclose(f);
    for(int trial=0;trial<3;trial++){
        RoutePlanState s=locked_tee();
        RoutePhotoInput in={.now_ms=7826,.odo=odo,.heading_mdeg=trial==1?90000:heading,.yaw_valid=1,.line_valid=1,.speed_mm_s=1000,.observe_limit_mm_s=1200,.cruise_mm_s=2000,.line_yaw_ref_mdeg_s=60000};
        if(trial==2){in.now_ms=7892;in.odo=166363;in.heading_mdeg=66844;in.line_valid=0;}
        RoutePhotoCommand out=route_plan_tick_photo(&s,&in);
        printf("route case=%d t=%u mm_to_tee=%d heading=%.3f next_step=%d reason=%d mean=%d yaw_ref=%d\n",trial,in.now_ms,vm_travel_mm(s.photo.corner_odo,in.odo),in.heading_mdeg*.001,s.step_idx,out.reason,out.mean_mm_s,out.yaw_ref_mdeg_s);
        if(trial==0)assert(s.step_idx==1 && !out.mean_mm_s && !out.yaw_ref_mdeg_s);
        if(trial==1)assert(s.step_idx==2);
        if(trial==2)assert(out.reason==PHOTO_REASON_STRAIGHT_LIMIT);
    }
}

