#ifndef MYGO_VISION_FEATURES_H
#define MYGO_VISION_FEATURES_H

#include "vision.h"

int vision_analyse(const Pixel *im, RouteView *v, int edge_mode, int *icon,
                   void (*service)(void));
int vision_component_guide(const Pixel *im, RouteView *v, void (*service)(void));
int vision_agree_on_guide(RouteView a, RouteView b);
int vision_recover_guide(const Pixel *im, RouteView *v, int near, int far,
                         int leaving, void (*service)(void));
int vision_current_pair(const Pixel *first, const Pixel *second, RouteView *v,
                        void (*service)(void));

#endif
