/**
 * @file replay_fields.c
 * @brief 主机离线对拍工具：逐帧回放实采 96×120 灰度图，并输出视觉、路径控制与轮速环的逐字段结果。
 */
#include <stdio.h>

#include "vision.h"
#ifdef PORTABLE_CONTROL
#include "outer_lap.h"
#include "outer_lap_params.h"
#else
#include "control.h"
enum { LEFT_COUNTS_PER_REV = 4002, RIGHT_COUNTS_PER_REV = 4209 };
#endif
#include "wheel_speed.h"

int main(int argc, char **argv)
{
    if (argc != 2) return 2;
    FILE *input = fopen(argv[1], "rb");
    if (!input) return 2;
    Pixel image[HEIGHT * WIDTH];
    size_t bytes;
    while ((bytes = fread(image, 1, sizeof image, input)) == sizeof image) {
        RouteView v = route_view(image);
        printf("%d,%d,%d,%d,%d,%d,%d,%d,%d", v.valid, v.near_x, v.far_x,
               v.elbow_y, v.side_y, v.diode_y, v.threshold, v.support, outer_corner(v));

        RouteControl route = {0};
        WheelLoop wheel[2] = {{0}};
        enter_phase(&route, STRAIGHT, 0, 0);
        for (int frame = 1; frame <= 4; ++frame) {
            route_decide(&route, v, 1, 0, 810, 60, 480 * frame, 505 * frame, 1);
            int goal[] = {route.left_command, route.right_command};
            int trim = wheel_balance(wheel, goal);
            int requested[2];
            speed_update(&wheel[0], goal[0], 40, LEFT_COUNTS_PER_REV, WHEEL_PERIOD_MS,
                         trim, LEFT_BREAKAWAY, &requested[0]);
            speed_update(&wheel[1], goal[1], 42, RIGHT_COUNTS_PER_REV, WHEEL_PERIOD_MS,
                         -trim, RIGHT_BREAKAWAY, &requested[1]);
            printf(",%d,%d,%d,%d,%d,%d", route.phase, route.fault, route.yaw_goal,
                   route.approach_count, goal[0], goal[1]);
            for (int side = 0; side < 2; ++side) {
                WheelLoop *w = &wheel[side];
                printf(",%d,%d,%d,%d,%d,%d,%d,%d", requested[side], w->speed,
                       w->integral, w->duty, w->sign, w->sign_ms, w->stall_ms, w->deficit_ms);
            }
        }
        putchar('\n');
    }
    int failed = bytes != 0 || ferror(input);
    fclose(input);
    return failed ? 3 : 0;
}
