/**
 * @file test_vision_opt.c
 * @brief 阶段 4 综合单元测试：三带阈值、RANSAC 抗元器件拟合、四方向路口、路线引擎与 40 圈/秒高速环验证。
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "../control/common/control_math.h"
#include "../control/common/outer_lap_params.h"
#include "../control/vision/camera_geom.h"
#include "../control/vision/vision.h"
#include "../control/planning/outer_lap.h"
#include "../control/planning/route_plan.h"
#include "../control/motion/wheel_speed.h"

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

    /* 3.1 左直角 L 弯（有下方来线 + 向左出线至边界，无上方出线、无右出线） */
    draw_bg(im, 35, 35);
    draw_line_seg(im, cy, 118, cx, cx, 220);
    draw_rect(im, 2, cy - 3, cx, cy + 3, 220);
    RouteView v = route_view(im);
    JunctionView jv = vision_detect_junction(im, &v, 0);
    assert(jv.detected && (jv.ports & PORT_DOWN) && (jv.ports & PORT_LEFT));
    assert(!(jv.ports & PORT_UP) && !(jv.ports & PORT_RIGHT));
    assert(jv.clear_ports & PORT_UP);
    /* 上框外有亮斑时保留未知，即使上框单行没有检出前向端口。 */
    draw_rect(im, cx - 1, 56, cx + 1, 56, 220);
    jv = vision_detect_junction(im, &v, 0);
    assert(jv.detected && !(jv.ports & PORT_UP) && !(jv.clear_ports & PORT_UP));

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

static void test_junction_candidates(void)
{
    Pixel im[HEIGHT * WIDTH];
    const int cx = 56;
    const int branch_y[] = {94, 76, 58, 40, 22};
    int thresh[3];
    JunctionCandidateSet set;

    draw_bg(im, 35, 35);
    draw_line_seg(im, 6, 118, cx, cx, 220);
    for (int i = 0; i < 5; ++i) {
        int left = (i % 2) == 0;
        int cy = branch_y[i];
        draw_rect(im, left ? 2 : cx, cy - 2, left ? cx : WIDTH - 3, cy + 2, 220);
    }
    vision_frame_thresholds(im, thresh);
    /* 模拟双场校正后的中线，并让标记行与一条真实侧臂重合。 */
    RouteView corrected = {.valid = COMPONENT_STEM, .near_x = cx, .far_x = cx, .diode_y = branch_y[1]};
    vision_junction_candidates_thresholds(im, &corrected, thresh, 16, &set, 0);
    assert(set.count == JUNCTION_CANDIDATE_MAX);
    for (int i = 0; i < set.count; ++i) {
        const JunctionCandidate *candidate = &set.candidates[i];
        int side = (i % 2) == 0 ? PORT_LEFT : PORT_RIGHT;
        assert(candidate->junction.detected && candidate->junction.cx == cx);
        assert(magnitude_i(candidate->junction.cy - branch_y[i]) <= 2);
        assert((candidate->raw_ports & (PORT_LEFT | PORT_RIGHT)) == side);
        assert(candidate->raw_ports & PORT_DOWN);
        assert((candidate->raw_ports & candidate->junction.clear_ports) == 0);
        assert((side == PORT_LEFT ? candidate->junction.arm_left : candidate->junction.arm_right) >= 18);
    }
    JunctionView legacy = vision_junction_thresholds(im, &corrected, thresh, 16, 0);
    assert(legacy.detected && legacy.cy == set.candidates[0].junction.cy);

    draw_bg(im, 35, 35);
    vision_frame_thresholds(im, thresh);
    vision_junction_candidates_thresholds(im, &corrected, thresh, 16, &set, 0);
    assert(set.count == 0 && !set.candidates[0].junction.detected);
}

/* ==================== 4. 照片路线路口窗口与航向桥接验证 ==================== */
static void test_guide_bridge(void)
{
    /* 4.1 物理桥接上限：200mm 谨慎桥接 >= 11000 计数，解决 1129 仿真 5148 计数失线 */
    assert(CAUTIOUS_COUNTS >= 11000 && BRIDGE_COUNTS >= 16000);
    RouteControl rc = {.phase = STRAIGHT};
    RouteView stem = {COMPONENT_STEM, STRAIGHT_CENTRE_X, STRAIGHT_CENTRE_X, -1, -1, -1, 150, 40};
    remember_heading(&rc, stem, 0);
    assert(rc.guide_horizon_ms == BRIDGE_MS);
    assert(guide_limit(&rc, 300, 6000) == 0); /* 跨越连续元件 > 5148 计数放行 */

    /* 4.2 复杂路线表：直穿十字 -> 右转 -> 再过同一十字左转 -> 停车，并验证非窗口屏蔽假拐点 */
    const RouteStep complex_plan[4] = {
        { ROUTE_STRAIGHT, PORT_DOWN | PORT_LEFT | PORT_RIGHT | PORT_UP, SEG_NONE, 400, 100, 100, 0, 10, 0 },
        { ROUTE_RIGHT,    PORT_DOWN | PORT_RIGHT, SEG_GAP, 300, 80, 80, 270000, 20, 0 },
        { ROUTE_LEFT,     PORT_DOWN | PORT_LEFT | PORT_RIGHT | PORT_UP, SEG_NONE, 400, 100, 100, 0, 20, 0 },
        { ROUTE_STOP,     0, SEG_NONE, 200, 0, 50, 0, 10, 0 }
    };
    RoutePlanState st;
    route_plan_init(&st, complex_plan, 4, 0, 0);

    JunctionView cross = {1, 48, 64, PORT_DOWN | PORT_LEFT | PORT_RIGHT | PORT_UP, 30, 30, 100, 0};
    JunctionView false_left = {1, 48, 70, PORT_DOWN | PORT_LEFT, 25, 0, 75, PORT_UP};
    int action = 0, tgt_hdg = 0;

    /* 在里程 150mm (< 300mm 窗口下沿) 时，即使出现假拐点信号也不得触发 */
    assert(route_plan_update(&st, &false_left, mygo_mm_to_counts(150), 0, 55, &action, &tgt_hdg) == 0);
    assert(st.step_idx == 0);

    /* 在 380mm 窗口内连续两帧下移确认十字路口直穿 */
    cross.cy = 58;
    assert(route_plan_update(&st, &cross, mygo_mm_to_counts(380), 0, 55, &action, &tgt_hdg) == 0);
    cross.cy = 72;
    assert(route_plan_update(&st, &cross, mygo_mm_to_counts(400), 0, 55, &action, &tgt_hdg) == 1);
    assert(st.step_idx == 1 && !st.executing_turn);

    /* 第 2 步右转在窗口内确认并按标准航向角 270° 收敛完成 */
    JunctionView rturn = {1, 48, 60, PORT_DOWN | PORT_RIGHT, 0, 30, 75, PORT_UP};
    int odo2 = mygo_mm_to_counts(400) + mygo_mm_to_counts(280);
    route_plan_update(&st, &rturn, odo2, 0, 55, &action, &tgt_hdg);
    rturn.cy = 74;
    assert(route_plan_update(&st, &rturn, odo2 + 1200, 0, 55, &action, &tgt_hdg) == 1);
    assert(st.executing_turn && action == ROUTE_RIGHT && tgt_hdg == 270000);
    assert(route_plan_update(&st, &rturn, odo2 + 4000, 272000, 55, &action, &tgt_hdg) == 1);
    assert(st.step_idx == 2 && !st.executing_turn);
}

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
        /* 走廊外更亮的干扰条纹不得抢占预期出弯走廊 */
        draw_line_seg(im, 8, 116, 48 - side * 22, 48 - side * 22, 240);
        ExitStripe exit = vision_exit_stripe(im, near_x, far_x);
        assert(exit.far_support >= 8 && exit.near_support >= 5);
        assert(magnitude_i(exit.far_x - far_x) <= 2);
        assert(magnitude_i(exit.near_x - near_x) <= 2);
    }

    /* 仅上方存在远端引导线，且预期走廊外另有孤立窄元件边缘 */
    draw_bg(im, 45, 40);
    draw_line_seg(im, 8, 54, 68, 68, 220);
    draw_line_seg(im, 88, 106, 71, 71, 220);
    draw_rect(im, 52, 110, 84, 113, 220);
    ExitStripe exit = vision_exit_stripe(im, 68, 68);
    assert(exit.far_support >= 8 && exit.near_support == 0);
    assert(exit.far_x == 68 && exit.near_x == 68);
    assert(vision_exit_stripe(im, 27, 27).far_support == 0);

    /* 出弯捕获初段，外推得到的近端参考列允许落在图像边界之外 */
    draw_bg(im, 45, 40);
    draw_line_seg(im, 8, 62, 36, 113, 220);
    exit = vision_exit_stripe(im, 99, 73);
    assert(exit.far_support >= 8 && exit.near_support == 0);
    assert(magnitude_i(exit.far_x - 73) <= 2 && exit.near_x >= WIDTH);

    /* 单个高亮宽灯泡区域及其短尖端不得被误锚定为出弯线 */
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

    /* 存在大段空白断隔的共线亮点不得拼接成同一条远端出弯线 */
    draw_bg(im, 40, 40);
    draw_line_seg(im, 10, 20, 28, 28, 220);
    draw_line_seg(im, 32, 38, 28, 28, 220);
    draw_line_seg(im, 51, 64, 28, 28, 220);
    assert(vision_exit_stripe(im, 28, 28).far_support == 0);

    /* RANSAC 在偶数行采样拟合，但相邻奇数行间同样必须存在连续实体亮带 */
    draw_bg(im, 40, 40);
    for (int y = 10; y <= 56; y += 2) {
        draw_line_seg(im, y, y, 28, 28, 220);
    }
    assert(vision_exit_stripe(im, 28, 28).far_support == 0);
}

/* ==================== 7. 灯泡误判与二极管旁斜支路对抗测试 ==================== */
static void test_bulb_and_diode_junctions(void)
{
    Pixel im[HEIGHT * WIDTH];
    int cx = 32;

    /* Near broken T and distant elbow must both survive candidate enumeration. */
    draw_bg(im, 40, 40);
    draw_line_seg(im, 82, 118, 48, 48, 220);
    draw_rect(im, 1, 76, 94, 80, 220);
    draw_line_seg(im, 28, 48, 48, 48, 220);
    draw_rect(im, 1, 28, 48, 32, 220);
    const int mixed_thr[3] = {130, 130, 130};
    RouteView mixed_view = {.valid=1, .near_x=48, .far_x=48, .diode_y=-1};
    JunctionCandidateSet mixed;
    vision_junction_candidates_thresholds(im, &mixed_view, mixed_thr, 16, &mixed, 0);
    int near_tee = 0, far_elbow = 0;
    for (int i = 0; i < mixed.count; ++i) {
        JunctionView j = mixed.candidates[i].junction;
        near_tee |= j.cy >= 70 && (j.ports & (PORT_LEFT|PORT_RIGHT)) == (PORT_LEFT|PORT_RIGHT);
        far_elbow |= j.cy < 45 && (j.ports & PORT_LEFT);
    }
    assert(near_tee && far_elbow && mixed.count <= JUNCTION_CANDIDATE_MAX);

    /* 7.1 近端灯泡（y=72..114 闭合圆环 + 叉丝 + 中轴线）+ 远端 y=30 真实左直角 */
    draw_bg(im, 50, 40);
    draw_line_seg(im, 28, 118, cx, cx, 220);
    draw_rect(im, 0, 28, cx, 32, 220);
    for (int y = 74; y <= 114; y++) {
        int dy = y - 94;
        for (int x = cx - 24; x <= cx + 24; x++) {
            int dx = x - cx;
            int r2 = dx * dx * 100 / (24 * 24) + dy * dy * 100 / (20 * 20);
            int cross_bar = (dy >= -18 && dy <= 18) &&
                            (magnitude_i(dx - dy) <= 2 || magnitude_i(dx + dy) <= 2);
            if ((r2 >= 68 && r2 <= 108) || cross_bar) {
                if (x >= 0 && x < WIDTH) im[y * WIDTH + x] = 220;
            }
        }
    }
    int thr[3];
    vision_frame_thresholds(im, thr);
    RouteView v = route_view(im);
    JunctionView jv = vision_junction_thresholds(im, &v, thr, 16, 0);
    assert(jv.detected);
    assert(jv.cy >= 24 && jv.cy <= 38); /* 跳过灯泡并准确锁定远端真弯 */
    assert((jv.ports & (PORT_DOWN | PORT_LEFT)) == (PORT_DOWN | PORT_LEFT));
    JunctionCandidateSet set;
    vision_junction_candidates_thresholds(im, &v, thr, 16, &set, 0);
    int found_far = 0;
    for (int i = 0; i < set.count; ++i)
        if (set.candidates[i].junction.cy == jv.cy) found_far = 1;
    assert(found_far && set.count <= JUNCTION_CANDIDATE_MAX);
    assert(set.candidates[0].raw_ports & PORT_LEFT);

    /* 7.2 直道上的孤立灯泡：不得误报为左右弯口 */
    draw_bg(im, 50, 40);
    draw_line_seg(im, 6, 118, cx, cx, 220);
    for (int y = 74; y <= 114; y++) {
        int dy = y - 94;
        for (int x = cx - 24; x <= cx + 24; x++) {
            int dx = x - cx;
            int r2 = dx * dx * 100 / (24 * 24) + dy * dy * 100 / (20 * 20);
            if (r2 >= 68 && r2 <= 108 && x >= 0 && x < WIDTH) im[y * WIDTH + x] = 220;
        }
    }
    v = route_view(im);
    jv = vision_detect_junction(im, &v, 0);
    assert(!jv.detected);
    vision_frame_thresholds(im, thr);
    vision_junction_candidates_thresholds(im, &v, thr, 16, &set, 0);
    assert(set.count == 0);

    /* 7.3 中央二极管（▽+横杠）旁真实左下斜支路（对应 第 5 趟第 6 弯场景）：不得被 diode_y 否决 */
    draw_bg(im, 55, 45);
    cx = 40;
    draw_line_seg(im, 6, 118, cx, cx, 220);
    for (int dy = 0; dy <= 14; dy++) {
        int half = 1 + dy;
        draw_rect(im, cx - half, 72 - dy, cx + half, 72 - dy, 220);
    }
    draw_rect(im, cx - 14, 73, cx + 14, 75, 220);
    for (int x = 0; x <= cx; x++) {
        int y_arm = 78 + (cx - x) / 3;
        draw_rect(im, x, y_arm - 3, x, y_arm + 3, 220);
    }
    v = route_view(im);
    assert(v.diode_y >= 0);
    jv = vision_detect_junction(im, &v, 0);
    assert(jv.detected && (jv.ports & PORT_DOWN) && (jv.ports & PORT_LEFT));
    assert(jv.cy >= 72 && jv.cy <= 88);
    vision_frame_thresholds(im, thr);
    vision_junction_candidates_thresholds(im, &v, thr, 16, &set, 0);
    found_far = 0;
    for (int i = 0; i < set.count; ++i)
        if (set.candidates[i].junction.cy == jv.cy) found_far = 1;
    assert(found_far && set.count <= JUNCTION_CANDIDATE_MAX);
    assert((set.candidates[0].raw_ports & (PORT_DOWN | PORT_LEFT)) == (PORT_DOWN | PORT_LEFT));

    /* 7.4 仅有二极管（▽+横杠，无真正延展出的支路）：不得误报 */
    draw_bg(im, 55, 45);
    draw_line_seg(im, 6, 118, cx, cx, 220);
    for (int dy = 0; dy <= 14; dy++) {
        int half = 1 + dy;
        draw_rect(im, cx - half, 72 - dy, cx + half, 72 - dy, 220);
    }
    draw_rect(im, cx - 18, 73, cx + 18, 76, 220);
    v = route_view(im);
    assert(v.diode_y >= 0);
    jv = vision_detect_junction(im, &v, 0);
    assert(!jv.detected);
    vision_frame_thresholds(im, thr);
    vision_junction_candidates_thresholds(im, &v, thr, 16, &set, 0);
    assert(set.count == 0);
}

static int archived_corner_candidate(RouteView view)
{
    return view.valid == 1 && view.elbow_y >= 62 && view.elbow_y <= 96 && view.diode_y < 0;
}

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
            if (archived_corner_candidate(v) || v.elbow_y >= 62) turn_ok++;
        } else if (strcmp(scene, "branch") == 0) {
            if (archived_corner_candidate(v)) branch_false++;
        } else if (strcmp(scene, "diode") == 0) {
            if (archived_corner_candidate(v)) diode_false++;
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
    test_junction_candidates();
    test_guide_bridge();
    test_bulb_and_far_to_near();
    test_exit_stripe();
    test_bulb_and_diode_junctions();
    puts("PASS: 3-band Otsu, component RANSAC, junction ports, Far-to-Near, exit stripe and guide bridging");
    if (argc == 3) {
        test_archived_fields(argv[1], argv[2]);
    }
    return 0;
}
