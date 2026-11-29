#ifndef MYGO_ROUTE_VISION_H
#define MYGO_ROUTE_VISION_H

#include "control_math.h"

/* The image is oriented with the vehicle at the bottom. */
enum { WIDTH=96, HEIGHT=120, STRAIGHT_CENTRE_X=45 };
enum { OBJECT_GUIDE=2, MATCHING_FIELDS=3 };
typedef unsigned char Pixel;
typedef struct { int valid, near_x, far_x, elbow_y, side_y, diode_y, threshold, support; } RouteView;
enum { PAIRED_GAP=5, COMPONENT_STEM=6 };
enum { FIND_EXIT=1, FIND_COMPONENT=2 };

int cruise_stripe(RouteView v);
int vision_adaptive_cut(const Pixel *im);
int vision_stripe(const Pixel *row, int x, int t);
int vision_width_at(const Pixel *im, int y, int x, int t, int *left, int *right);
RouteView route_view_serviced(const Pixel *im, void (*service)(void));
RouteView route_view(const Pixel *im);

#endif
