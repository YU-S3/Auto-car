#include <stdio.h>
#include "../control/route_plan.h"

int main(void) {
    for (int i = 0; i < MYGO_FINAL_28CORNER_STEP_COUNT; ++i) {
        const RouteStep *s = &MYGO_FINAL_28CORNER_PLAN[i];
        const char *action;
        switch (s->action) {
            case ROUTE_LEFT: action = "ROUTE_LEFT"; break;
            case ROUTE_RIGHT: action = "ROUTE_RIGHT"; break;
            case ROUTE_STRAIGHT: action = "ROUTE_STRAIGHT"; break;
            case ROUTE_STOP: action = "ROUTE_STOP"; break;
            default: return 1;
        }
        printf("%s,%d,%d,%d,%d\n", action, s->expected_ports, s->forbidden_ports,
               s->target_heading_mdeg, s->dist_mm);
    }
    return 0;
}
