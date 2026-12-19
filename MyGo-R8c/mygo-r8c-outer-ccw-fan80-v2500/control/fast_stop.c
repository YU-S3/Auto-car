/* Instantiate the sealed A1 stop controller with its field-tested 8 m/s²
 * model. The cruise planner in fast_route.c uses the profile's 9 m/s². */
#if defined(MYGO_FAST_ROUTE) && MYGO_FAST_ROUTE
#undef MYGO_MODEL_BRAKE
#define MYGO_MODEL_BRAKE FAST_STOP_DECEL_MPS2
#include "fast_route.h"

void fast_stop_targets(MotionServo *servo, float yaw, float scale, float max_rps, float dt, int goal[2])
{
    motion_targets(servo, 0.f, 0.f, yaw, 0, scale, max_rps, dt, goal);
    for (int i = 0; i < 2; ++i)
        if (goal[i] < 0 || servo->forward <= 0.f) goal[i] = 0;
}
#endif
