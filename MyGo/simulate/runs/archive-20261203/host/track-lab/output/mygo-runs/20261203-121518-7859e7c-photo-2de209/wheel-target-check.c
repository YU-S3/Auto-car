/* Isolate the committed wheel allocator. Compile with -I <firmware project>. */
#define main original_app_regression
#include "host/test_vehicle_app.c"
#undef main

int main(void)
{
    puts("yaw_goal_deg_s,gyro_deg_s,plan_mps,allocated_mean_mps,left_rps,right_rps");
    const int rates[] = {0, 5, 10, 20, -20};
    for (unsigned row = 0; row < sizeof rates / sizeof rates[0]; ++row) {
        Vehicle v = {0};
        const int yaw = rates[row] * 1000;
        for (int tick = 0; tick < 1000; ++tick) {
            int goal[2] = {0};
            photo_wheel_targets(&v, 1022, yaw, yaw, 2, goal);
            v.target[0] = goal[0];
            v.target[1] = goal[1];
        }
        printf("%d,%d,1.022,%.5f,%.3f,%.3f\n", rates[row], rates[row],
               0.5 * (vehicle_model_wheel_mps(0, v.target[0]) + vehicle_model_wheel_mps(1, v.target[1])),
               0.001 * v.target[0], 0.001 * v.target[1]);
    }
    return 0;
}
