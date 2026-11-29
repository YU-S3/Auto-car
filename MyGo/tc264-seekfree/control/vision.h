#ifndef MYGO_ROUTE_VISION_H
#define MYGO_ROUTE_VISION_H

/* The image is oriented with the vehicle at the bottom. */
enum { WIDTH=96, HEIGHT=120 };
typedef unsigned char Pixel;
typedef struct { int valid, near_x, far_x, elbow_y, side_y, diode_y, threshold, support; } RouteView;

RouteView route_view(const Pixel *im);

#endif
