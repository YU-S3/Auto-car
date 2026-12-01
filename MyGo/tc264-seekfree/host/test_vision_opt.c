/**
 * @file test_vision_opt.c
 * @brief 阶段 4 综合单元测试：三带阈值、RANSAC 抗元器件拟合、四方向路口、路线引擎与 40 圈/秒高速环验证。
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "../control/camera_geom.h"
#include "../control/control_math.h"
#include "../control/outer_lap.h"
#include "../control/outer_lap_params.h"
#include "../control/route_plan.h"
#include "../control/vision.h"
#include "../control/wheel_speed.h"

/* ==================== 合成测试场景生成器 ==================== */

static void draw_bg(Pixel im[HEIGHT * WIDTH], int near_bg, int far_bg)
{
    for (int y = 0; y < HEIGHT; y++) {
        int bg = far_bg + (near_bg - far_bg) * y / (HEIGHT - 1);
        for (int x = 0; x < WIDTH; x++) {
            im[y * WIDTH + x] = (Pixel)bg;
        }
    }
}

static void draw_rect(Pixel im[HEIGHT * WIDTH], int x0, int y0, int x1, int y1, int val)
{
    x0 = bound(x0, 0, WIDTH - 1);
    x1 = bound(x1, 0, WIDTH - 1);
    y0 = bound(y0, 0, HEIGHT - 1);
    y1 = bound(y1, 0, HEIGHT - 1);
    for (int y = y0; y <= y1; y++) {
        for (int x = x0; x <= x1; x++) {
            im[y * WIDTH + x] = (Pixel)val;
        }
    }
}

/* 绘制带透视宽度的垂直或轻微斜线（默认中心 cx） */
static void draw_line_seg(Pixel im[HEIGHT * WIDTH], int y0, int y1, int cx_far, int cx_near, int val)
{
    for (int y = y0; y <= y1; y++) {
        int cx = cx_far + (cx_near - cx_far) * y / (HEIGHT - 1);
        int half_w = vision_expected_width(y) / 2;
        if (half_w < 1) half_w = 1;
        draw_rect(im, cx - half_w, y, cx + half_w, y, val);
    }
}

/* ==================== 1. 三带梯度光照与强反光测试 ==================== */
static void test_three_band_threshold(void)
{
    Pixel im[HEIGHT * WIDTH];
    /* 远端偏暗(40)、近端蓝底渐变较亮(110)，在近端左侧叠加高亮反光斑(230) */
    draw_bg(im, 110, 40);
    draw_line_seg(im, 6, 40, 46, 46, 150);
    draw_line_seg(im, 41, 116, 46, 46, 225);
    /* 近端大面积高亮反光斑（不覆盖中心导线） */
    draw_rect(im, 6, 84, 34, 116, 235);
    draw_rect(im, 60, 84, 90, 116, 235);

    int thresh[3];
    vision_band_thresholds(im, thresh);
    assert(thresh[0] < thresh[2]); /* 远带阈值低于近带，保护远端细线 */

    RouteView v = route_view(im);
    assert(v.valid > 0);
    assert(magnitude_i(v.near_x - 46) <= 4);
    assert(magnitude_i(v.far_x - 46) <= 4);
}

/* ==================== 2. 多类元器件抗干扰与零误判拐角测试 ==================== */
static void test_component_robustness(void)
{
    Pixel im[HEIGHT * WIDTH];
    int cx = 46;

    /* 2.1 单断口电容（y=64..82 断开 + 左右极板横杠） */
    draw_bg(im, 40, 40);
    draw_line_seg(im, 6, 63, cx, cx, 220);
    draw_line_seg(im, 83, 117, cx, cx, 220);
    draw_rect(im, cx - 10, 64, cx + 10, 67, 220);
    draw_rect(im, cx - 10, 79, cx + 10, 82, 220);
    RouteView v = route_view(im);
    assert(v.valid > 0 && v.elbow_y < 0);
    assert(magnitude_i(v.near_x - cx) <= 4 && magnitude_i(v.far_x - cx) <= 4);

    /* 2.2 三断口电池（3 组断口+长短极板） */
    draw_bg(im, 40, 40);
    draw_line_seg(im, 6, 48, cx, cx, 220);
    draw_line_seg(im, 98, 117, cx, cx, 220);
    draw_rect(im, cx - 14, 52, cx + 14, 55, 220);
    draw_rect(im, cx - 8, 62, cx + 8, 65, 220);
    draw_rect(im, cx - 14, 72, cx + 14, 75, 220);
    draw_rect(im, cx - 8, 82, cx + 8, 85, 220);
    draw_rect(im, cx - 14, 90, cx + 14, 93, 220);
    v = route_view(im);
    assert(v.valid > 0 && v.elbow_y < 0);
    assert(magnitude_i(v.near_x - cx) <= 4 && magnitude_i(v.far_x - cx) <= 4);

    /* 2.3 多环空心电感 + 不对称三极管组合（复现 1129 仿真失败场景特征） */
    draw_bg(im, 40, 40);
    draw_line_seg(im, 6, 36, cx, cx, 220);
    draw_line_seg(im, 96, 117, cx, cx, 220);
    /* 中上部多环电感 */
    for (int y = 40; y <= 60; y += 6) {
        draw_rect(im, cx - 12, y, cx - 8, y + 3, 220);
        draw_rect(im, cx + 8, y, cx + 12, y + 3, 220);
    }
    /* 下部三极管：左侧斜腿延伸 14px + 横杠，但不延伸至边界 */
    draw_rect(im, cx - 12, 70, cx - 2, 73, 220);
    draw_rect(im, cx - 10, 76, cx + 10, 79, 220);
    for (int k = 0; k < 12; k++) {
        draw_rect(im, cx - 8 + k, 80 + k, cx - 6 + k, 81 + k, 220);
    }
    v = route_view(im);
    JunctionView jv = vision_detect_junction(im, &v, 0);
    assert(v.valid > 0 && v.elbow_y < 0);
    assert(!jv.detected); /* 非对称三极管绝不可被判成左/右直角路口 */
    assert(magnitude_i(v.near_x - cx) <= 5 && magnitude_i(v.far_x - cx) <= 5);

    /* 2.4 实心三角二极管（高反光实心三角形） */
    draw_bg(im, 40, 40);
    draw_line_seg(im, 6, 117, cx, cx, 220);
    for (int dy = 0; dy <= 16; dy++) {
        int half = 16 - dy;
        draw_rect(im, cx - half, 66 - dy, cx + half, 66 - dy, 220);
    }
    v = route_view(im);
    jv = vision_detect_junction(im, &v, 0);
    assert(v.valid > 0 && v.elbow_y < 0);
    assert(!jv.detected);
}

/* ==================== 3. 四方向路口与臂延伸检测测试 ==================== */
static void test_junction_detection(void)
{
    Pixel im[HEIGHT * WIDTH];
    int cx = 48, cy = 72;

    /* 3.1 外圈左直角 L 弯（有下方来线 + 向左出线至边界，无上方出线、无右出线） */
    draw_bg(im, 35, 35);
    draw_line_seg(im, cy, 118, cx, cx, 220);
    draw_rect(im, 2, cy - 3, cx, cy + 3, 220);
    RouteView v = route_view(im);
    JunctionView jv = vision_detect_junction(im, &v, 0);
    assert(jv.detected && (jv.ports & PORT_DOWN) && (jv.ports & PORT_LEFT));
    assert(!(jv.ports & PORT_UP) && !(jv.ports & PORT_RIGHT));

    /* 3.2 右直角弯（下 + 右至边界） */
    draw_bg(im, 35, 35);
    draw_line_seg(im, cy, 118, cx, cx, 220);
    draw_rect(im, cx, cy - 3, WIDTH - 3, cy + 3, 220);
    v = route_view(im);
    jv = vision_detect_junction(im, &v, 0);
    assert(jv.detected && (jv.ports & PORT_DOWN) && (jv.ports & PORT_RIGHT));
    assert(!(jv.ports & PORT_LEFT) && !(jv.ports & PORT_UP));

    /* 3.3 T 型三岔口（下 + 左 + 上） */
    draw_bg(im, 35, 35);
    draw_line_seg(im, 6, 118, cx, cx, 220);
    draw_rect(im, 2, cy - 3, cx, cy + 3, 220);
    v = route_view(im);
    jv = vision_detect_junction(im, &v, 0);
    assert(jv.detected && (jv.ports & (PORT_DOWN | PORT_LEFT | PORT_UP)) == (PORT_DOWN | PORT_LEFT | PORT_UP));
    assert(!(jv.ports & PORT_RIGHT));

    /* 3.4 十字交叉口（下 + 左 + 上 + 右） */
    draw_bg(im, 35, 35);
    draw_line_seg(im, 6, 118, cx, cx, 220);
    draw_rect(im, 2, cy - 3, WIDTH - 3, cy + 3, 220);
    v = route_view(im);
    jv = vision_detect_junction(im, &v, 0);
    assert(jv.detected && jv.ports == (PORT_DOWN | PORT_LEFT | PORT_UP | PORT_RIGHT));
}

/* ==================== 4. RoutePlan 通用路线引擎与桥接验证 ==================== */
static void test_route_plan_and_bridge(void)
{
    /* 4.1 物理桥接上限：200mm 谨慎桥接 >= 11000 计数，解决 1129 仿真 5148 计数失线 */
    assert(CAUTIOUS_COUNTS >= 11000 && BRIDGE_COUNTS >= 16000);
    RouteControl rc = {0};
    enter_phase(&rc, STRAIGHT, 0, 0);
    RouteView stem = {COMPONENT_STEM, STRAIGHT_CENTRE_X, STRAIGHT_CENTRE_X, -1, -1, -1, 150, 40};
    remember_heading(&rc, stem, 0);
    assert(rc.guide_horizon_ms == BRIDGE_MS);
    assert(guide_limit(&rc, 300, 6000) == 0); /* 跨越连续元件 > 5148 计数放行 */

    /* 4.2 复杂路线表：直穿十字 R1 -> 右转 -> 再过同一十字 R2 左转 -> 停车，且非窗口屏蔽假拐点 */
    const RouteStep complex_plan[4] = {
        { ROUTE_STRAIGHT, PORT_DOWN | PORT_LEFT | PORT_RIGHT | PORT_UP, SEG_NONE, 400, 100, 100, 0, 10 },
        { ROUTE_RIGHT,    PORT_DOWN | PORT_RIGHT, SEG_GAP, 300, 80, 80, 270000, 20 },
        { ROUTE_LEFT,     PORT_DOWN | PORT_LEFT | PORT_RIGHT | PORT_UP, SEG_NONE, 400, 100, 100, 0, 20 },
        { ROUTE_STOP,     0, SEG_NONE, 200, 0, 50, 0, 10 }
    };
    RoutePlanState st;
    route_plan_init(&st, complex_plan, 4, 0, 0);

    JunctionView cross = {1, 48, 64, PORT_DOWN | PORT_LEFT | PORT_RIGHT | PORT_UP, 30, 30, 100};
    JunctionView false_left = {1, 48, 70, PORT_DOWN | PORT_LEFT, 25, 0, 75};
    int action = 0, tgt_hdg = 0;

    /* 在里程 150mm (< 300mm 窗口下沿) 时，即使有假拐点信号也不得触发 */
    assert(route_plan_update(&st, &false_left, mygo_mm_to_counts(150), 0, 55, &action, &tgt_hdg) == 0);
    assert(st.step_idx == 0);

    /* 在 380mm 窗口内连续两帧下移确认十字 R1 直穿 */
    cross.cy = 58;
    assert(route_plan_update(&st, &cross, mygo_mm_to_counts(380), 0, 55, &action, &tgt_hdg) == 0);
    cross.cy = 72;
    assert(route_plan_update(&st, &cross, mygo_mm_to_counts(400), 0, 55, &action, &tgt_hdg) == 1);
    assert(st.step_idx == 1 && !st.executing_turn);

    /* 第 2 步右转在窗口内确认并按标准航向角 270° 收敛完成 */
    JunctionView rturn = {1, 48, 60, PORT_DOWN | PORT_RIGHT, 0, 30, 75};
    int odo2 = mygo_mm_to_counts(400) + mygo_mm_to_counts(280);
    route_plan_update(&st, &rturn, odo2, 0, 55, &action, &tgt_hdg);
    rturn.cy = 74;
    assert(route_plan_update(&st, &rturn, odo2 + 1200, 0, 55, &action, &tgt_hdg) == 1);
    assert(st.executing_turn && action == ROUTE_RIGHT && tgt_hdg == 270000);
    assert(route_plan_update(&st, &rturn, odo2 + 4000, 272000, 55, &action, &tgt_hdg) == 1);
    assert(st.step_idx == 2 && !st.executing_turn);
}

/* ==================== 5. 40 圈/秒高速轮速闭环与制动距离测试 ==================== */
static void test_highspeed_profile(void)
{
    SpeedProfile hi = mygo_high_speed_profile();
    assert(hi.cruise_mrps == 40000 && hi.max_wheel_mrps >= 48000);

    /* 40 圈/秒减速到 14 圈/秒（55 rev/s^2）的制动计数验证 */
    int brake_cnt = mygo_braking_counts(40000, 14000, hi.decel_rps2);
    /* (1600 - 196) / 110 ≈ 12.76 转 ≈ 53723 计数 */
    assert(brake_cnt > 50000 && brake_cnt < 58000);

    /* 5 ms 周期下编码器 950 counts/5ms (≈45.1 rev/s) 不得被旧 1800 限幅截断且占空比可控 */
    WheelLoop w = {0};
    int req = 0, duty = 0;
    for (int i = 0; i < 40; i++) {
        duty = speed_update_profiled(&w, 40000, 800, RIGHT_COUNTS_PER_REV, 5, 0, RIGHT_BREAKAWAY, &hi, &req);
    }
    assert(req == 40000 && w.speed > 35000 && duty > 0 && duty <= RUN_DUTY_LIMIT);

    /* 高速加速斜率 +35 rev/s^2 -> 5 ms 步进 174 mrps */
    int g[2] = {40000, 40000}, last[2] = {0, 0}, settle = 0;
    RouteView clean = {1, STRAIGHT_CENTRE_X, STRAIGHT_CENTRE_X, -1, -1, -1, 160, 60};
    shape_wheel_targets_profiled(g, last, 5, 1, clean, 0, &hi, &settle);
    assert(settle == 0 && g[0] == 174 && g[1] == 174);
}

/* ==================== 6. 第二阶段新增：4-run 灯泡、Far-to-Near、干练转弯与 IMU 护栏测试 ==================== */
static void test_bulb_and_far_to_near(void)
{
    Pixel im[HEIGHT * WIDTH];
    int cx = 46;

    /* 6.1 4-run 空心灯泡斜入（左右圆环 + 内部 X 四段亮条纹 + 轻度偏斜） */
    draw_bg(im, 40, 40);
    draw_line_seg(im, 8, 38, cx, cx, 220);
    draw_line_seg(im, 86, 114, cx + 3, cx + 3, 220);
    for (int y = 42; y <= 82; y += 2) {
        int dy = magnitude_i(y - 62);
        int rx = 14 - dy / 3;
        if (rx < 6) rx = 6;
        /* 左外弧 + 右外弧 */
        draw_rect(im, cx - rx - 1, y, cx - rx + 1, y + 1, 220);
        draw_rect(im, cx + rx - 1, y, cx + rx + 1, y + 1, 220);
        /* 内部 X 两条斜交叉笔画（构成 4-run 对称行） */
        int ix = dy / 2;
        if (ix >= 3 && ix < rx - 2) {
            draw_rect(im, cx - ix - 1, y, cx - ix, y + 1, 220);
            draw_rect(im, cx + ix, y, cx + ix + 1, y + 1, 220);
        }
    }
    RouteView v = route_view(im);
    assert(v.valid > 0 && v.elbow_y < 0);
    assert(magnitude_i(v.far_x - cx) <= 6 && magnitude_i(v.near_x - (cx + 2)) <= 6);

    /* 6.2 Far-to-Near：远端直道在 x=48，近端 y=85..114 出现未接远线的孤立偏心短线 x=68 */
    draw_bg(im, 40, 40);
    draw_line_seg(im, 6, 54, 48, 48, 220);
    draw_line_seg(im, 85, 114, 68, 68, 220);
    v = route_view(im);
    assert(v.valid > 0 && v.elbow_y < 0);
    assert(magnitude_i(v.far_x - 48) <= 3 && magnitude_i(v.near_x - 48) <= 3);

    /* 6.3 far_only 模式（模拟 EXIT_FAR_LOCK 窗口：无视近端斜边干扰，由远端外推引导） */
    draw_bg(im, 40, 40);
    draw_line_seg(im, 8, 54, 46, 46, 220);
    for (int k = 0; k < 20; k++) {
        draw_rect(im, 20 + k, 84 + k, 24 + k, 85 + k, 220);
    }
    v = route_view_guided(im, 1, 0);
    assert(v.valid > 0 && v.elbow_y < 0);
    assert(magnitude_i(v.far_x - 46) <= 3 && magnitude_i(v.near_x - 46) <= 4);
}

static void test_exit_stripe(void)
{
    Pixel im[HEIGHT * WIDTH];
    for (int side = -1; side <= 1; side += 2) {
        int far_x = 48 + side * 20;
        int near_x = 48 + side * 26;
        draw_bg(im, 68, 35);
        draw_line_seg(im, 8, 116, 48 + side * 12, 48 + side * 30, 220);
        /* A stronger stripe elsewhere does not interfere with the outgoing corridor. */
        draw_line_seg(im, 8, 116, 48 - side * 22, 48 - side * 22, 240);
        ExitStripe exit = vision_exit_stripe(im, near_x, far_x);
        assert(exit.far_support >= 8 && exit.near_support >= 5);
        assert(magnitude_i(exit.far_x - far_x) <= 2);
        assert(magnitude_i(exit.near_x - near_x) <= 2);
    }

    /* Upper-only guide, with a separate narrow component edge within the expected corridor. */
    draw_bg(im, 45, 40);
    draw_line_seg(im, 8, 54, 68, 68, 220);
    draw_line_seg(im, 88, 106, 71, 71, 220);
    draw_rect(im, 52, 110, 84, 113, 220);
    ExitStripe exit = vision_exit_stripe(im, 68, 68);
    assert(exit.far_support >= 8 && exit.near_support == 0);
    assert(exit.far_x == 68 && exit.near_x == 68);
    assert(vision_exit_stripe(im, 27, 27).far_support == 0);

    /* The extrapolated near reference may be outside the image during acquisition. */
    draw_bg(im, 45, 40);
    draw_line_seg(im, 8, 62, 36, 113, 220);
    exit = vision_exit_stripe(im, 99, 73);
    assert(exit.far_support >= 8 && exit.near_support == 0);
    assert(magnitude_i(exit.far_x - 73) <= 2 && exit.near_x >= WIDTH);

    /* A single wide, bright lamp region and its short tip cannot anchor the exit. */
    draw_bg(im, 35, 35);
    draw_rect(im, 49, 18, 85, 46, 240);
    draw_rect(im, 64, 10, 70, 17, 240);
    for (int y = 47; y <= 67; y++) {
        draw_rect(im, 54, y, 58, y, 240);
        draw_rect(im, 76, y, 80, y, 240);
    }
    assert(vision_exit_stripe(im, 67, 67).far_support == 0);

    draw_bg(im, 45, 45);
    draw_line_seg(im, 8, 116, 28, 28, 60);
    assert(vision_exit_stripe(im, 28, 28).far_support == 0);

    /* Aligned marks with large gaps cannot be combined into one far stripe. */
    draw_bg(im, 40, 40);
    draw_line_seg(im, 10, 20, 28, 28, 220);
    draw_line_seg(im, 32, 38, 28, 28, 220);
    draw_line_seg(im, 51, 64, 28, 28, 220);
    assert(vision_exit_stripe(im, 28, 28).far_support == 0);

    /* RANSAC samples the even rows, but a stripe must also exist between them. */
    draw_bg(im, 40, 40);
    for (int y = 10; y <= 56; y += 2) {
        draw_line_seg(im, y, y, 28, 28, 220);
    }
    assert(vision_exit_stripe(im, 28, 28).far_support == 0);
}

static void test_crisp_bidirectional_turn_and_imu_guard(void)
{
    RouteControl rc = {0};
    rc.std_heading_mdeg = 0;
    rc.turn_dir = 1;
    enter_phase(&rc, STRAIGHT, 0, 0);

    /* 6.4 左转 -> 83° IMU 快速出弯 -> yaw_goal 清零 & EXIT_FAR_LOCK */
    begin_turn(&rc, 1, 1000, 1000, 810);
    assert(rc.phase == PIVOT && rc.turn_dir == 1);
    assert(rc.right_command > rc.left_command && rc.yaw_goal > 0);
    rc.heading_mdeg = 83000;
    int exited = pivot_imu_exit_check(&rc, 12000, 1500, 7500);
    assert(exited == 1 && rc.phase == STRAIGHT && rc.corners == 1);
    assert(rc.std_heading_mdeg == 90000 && rc.exit_lock_ms == MYGO_EXIT_FAR_LOCK_MS);

    /* 6.5 右转 (dir=-1) 围绕绝对正交航向 90° -> 0° 收敛并出弯 */
    begin_turn(&rc, -1, 10000, 10000, 810);
    assert(rc.phase == PIVOT && rc.turn_dir == -1);
    assert(rc.left_command > rc.right_command && rc.yaw_goal < 0);
    rc.heading_mdeg = 6000; /* 由 90° 右转 84° 到 6° */
    exited = pivot_imu_exit_check(&rc, -12000, 16500, 10500);
    assert(exited == 1 && rc.phase == STRAIGHT && rc.corners == 2);
    assert(rc.std_heading_mdeg == 0 && rc.exit_lock_ms == MYGO_EXIT_FAR_LOCK_MS);

    /* 6.6 直道 IMU ±15° 航向护栏：车体向右偏离 18°，视觉再往右拉偏时强行拉回 */
    rc.exit_lock_ms = 0;
    rc.heading_mdeg = -18000;
    RouteView bad_right = {1, 30, 30, -1, -1, -1, 150, 50};
    /* near_x=30 < 45 使视觉试图左转？注意坐标：near_x>45 表示线在右侧需右转 (offset<0) */
    bad_right.near_x = 64;
    bad_right.far_x = 64;
    route_decide(&rc, bad_right, 1, 0, 810, 20, 20000, 20000, 1);
    assert(rc.yaw_goal > 0 && rc.right_command > rc.left_command);

    /* 6.7 高速弯道轮差限幅验证 (模拟 76.8° 处 dr-dl=14000 不触发 fault=6) */
#if MYGO_HIGH_SPEED_MODE
    RouteControl hs = {0};
    enter_phase(&hs, STRAIGHT, 0, 0);
    begin_turn(&hs, 1, 0, 0, 810);
    hs.heading_mdeg = 76800;
    RouteView mid_turn = {0, 48, 48, -1, -1, -1, 150, 0};
    route_decide(&hs, mid_turn, 1, 0, 810, 15, 1000, 15000, 1);
    assert(hs.phase == PIVOT && hs.fault == 0);
#endif
}

/* ==================== 7. 实车 186 帧质量回归校验 ==================== */
static void test_archived_fields(const char *raw_path, const char *scene_path)
{
    FILE *fi = fopen(raw_path, "rb");
    FILE *fs = fopen(scene_path, "r");
    assert(fi && fs);
    Pixel im[HEIGHT * WIDTH];
    char scene[64];
    int total = 0, turn_total = 0, turn_ok = 0, branch_false = 0, diode_false = 0, stop_total = 0;

    while (fread(im, 1, sizeof im, fi) == sizeof im && fgets(scene, sizeof scene, fs)) {
        size_t len = strlen(scene);
        while (len && (scene[len - 1] == '\n' || scene[len - 1] == '\r')) scene[--len] = '\0';
        RouteView v = route_view(im);
        total++;
        if (strcmp(scene, "turn") == 0) {
            turn_total++;
            if (outer_corner(v) || v.elbow_y >= 62) turn_ok++;
        } else if (strcmp(scene, "branch") == 0) {
            if (outer_corner(v)) branch_false++;
        } else if (strcmp(scene, "diode") == 0) {
            if (outer_corner(v)) diode_false++;
        } else if (strcmp(scene, "stop") == 0) {
            stop_total++;
        }
    }
    fclose(fi);
    fclose(fs);
    printf("PASS real-car %d fields: turn=%d/%d branch_false=%d diode_false=%d stop=%d\n",
           total, turn_ok, turn_total, branch_false, diode_false, stop_total);
    assert(total == 186 && turn_total == 5 && turn_ok == 5);
    assert(branch_false == 0 && diode_false == 0);
}

int main(int argc, char **argv)
{
    test_three_band_threshold();
    test_component_robustness();
    test_junction_detection();
    test_route_plan_and_bridge();
    test_highspeed_profile();
    test_bulb_and_far_to_near();
    test_exit_stripe();
    test_crisp_bidirectional_turn_and_imu_guard();
    puts("PASS: 3-band Otsu, component RANSAC, Far-to-Near, exit stripe, crisp turns, IMU guard, RoutePlan and 40 rps profile");
    if (argc == 3) {
        test_archived_fields(argv[1], argv[2]);
    }
    return 0;
}
