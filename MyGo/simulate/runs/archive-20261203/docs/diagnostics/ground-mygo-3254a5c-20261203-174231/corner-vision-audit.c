/* Offline, single-image diagnostic. Args are unmodified 96x120 board fields. */
#include <stdio.h>
#include "vision.h"
#include "camera_geom.h"

int main(int argc, char **argv)
{
    puts("field,view_valid,fit_valid,fit_near,fit_far,node,row,ports,clear_ports,confidence,cut_far,cut_mid,cut_near");
    for (int i = 1; i < argc; ++i) {
        Pixel image[WIDTH * HEIGHT];
        FILE *f = fopen(argv[i], "rb");
        if (!f || fread(image, 1, sizeof image, f) != sizeof image) return 1;
        fclose(f);
        int cuts[3], near = -1, far = -1, support = 0;
        int global = vision_frame_thresholds(image, cuts);
        RouteView view = vision_route_thresholds(image, 0, cuts, global, NULL);
        int fitted = vision_fit_centerline(image, cuts, &near, &far, &support, NULL);
        JunctionView node = vision_junction_thresholds(image, &view, cuts, PHOTO_PREVIEW_ROW, NULL);
        printf("%s,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n", argv[i], view.valid, fitted, near, far,
               node.detected, node.cy, node.ports, node.clear_ports, node.confidence, cuts[0], cuts[1], cuts[2]);
    }
    return 0;
}
