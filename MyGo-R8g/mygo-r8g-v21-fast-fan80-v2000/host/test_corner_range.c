/* Pass the camera-start-20261219 directory with the original 96x120 frames. */
#include "../control/fast_route.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

int main(int argc, char **argv)
{
    assert(argc == 2);
    int pairs=0, max_delta=0;
    for (int cm=30; cm<=60; cm+=10) {
        const RouteStep step={.action=ROUTE_LEFT,.expected_ports=PORT_DOWN|PORT_LEFT,
                              .forbidden_ports=PORT_UP,.dist_mm=cm*10};
        JunctionView prev={0};
        for (int i=0; i<10; ++i) {
            char path[1024];
            snprintf(path,sizeof path,"%s/corner3-%dcm-lights-off/shot-%d.raw",argv[1],cm,i);
            FILE *fp=fopen(path,"rb");
            Pixel pixels[WIDTH*HEIGHT];
            assert(fp && fread(pixels,1,sizeof pixels,fp)==sizeof pixels && fgetc(fp)==EOF);
            fclose(fp);
            int th[3], global=vision_frame_thresholds(pixels,th);
            RouteView view=vision_route_thresholds(pixels,0,th,global,NULL);
            JunctionView j=vision_junction_thresholds(pixels,&view,th,PHOTO_PREVIEW_ROW,NULL);
            assert(j.detected && j.ports==(PORT_DOWN|PORT_LEFT));
            assert(j.elbow_range_mm==0);
            const int range=vision_ground_range_mm(j.cy);
            printf("%d mm shot %d: cy=%d range=%d mm\n",cm*10,i,j.cy,range);
            if (i>0) {
                FastRoute r;
                fast_route_init(&r,&step,1,0,0,0);
                assert(!fast_route_observe(&r,0,1,15,0,0,prev) && r.candidate);
                assert(r.candidate_mm==vision_ground_range_mm(prev.cy));
                const int delta=abs(range-r.candidate_mm);
                assert(delta<=55);
                if (delta>max_delta) max_delta=delta;
                assert(fast_route_observe(&r,0,2,30,0,0,j) && r.anchored);
                assert(r.anchor_odo_mm==(vision_ground_range_mm(prev.cy)+range+1)/2);
                ++pairs;
            }
            prev=j;
        }
    }
    assert(pairs==36);
    printf("PASS test_corner_range: 40 static captures, %d/36 pairs anchored, max delta=%d mm\n",
           pairs,max_delta);
    return 0;
}
