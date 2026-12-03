/**
 * @file camera_geom.h
 * @brief 相机透视先验表、竞赛规则物理不变量及里程换算辅助函数。
 *
 * 设计原则：
 *   - 赛道规则固定量（引导线宽 2 cm、印刷元件外框 <= 15 cm × 15 cm）与特定场地总尺寸解耦；
 *   - 切换实车蓝底白线与仿真图、或更换相机安装高度/俯仰角时，仅调整本文件的标定常量即可。
 */
#ifndef MYGO_CAMERA_GEOM_H
#define MYGO_CAMERA_GEOM_H

#include "control_math.h"
#include "outer_lap_params.h"
#define PHOTO_PREVIEW_ROW              16    /* 拐角/路口预检测起始行号 */
#define PHOTO_CONFIRM_ROW              24    /* 拐角强确认最小行号 */
#define PHOTO_RANGE_ERROR_MM           25    /* 地面投影测距单边保守误差裕量 (mm) */
#define PHOTO_CONFIRM_BAND_MM          150   /* 连续两帧确认弯口所需的物理确认带宽 (mm) */
#define PHOTO_FALLBACK_MM_S            280   /* 无有效视觉流时退化为纯盲走兜底限速 (mm/s) */



/* ==================== 车轮与赛道规则物理不变量 ==================== */
enum {
    WHEEL_DIAMETER_MM = 23,       /* 轮胎外径 (mm)，周长约 72.26 mm */
    TRACK_LINE_WIDTH_MM = 20,     /* 赛规标准白线宽度 (2 cm) */
    COMPONENT_MAX_SIZE_MM = 150   /* 赛规标准印刷元件最大边框 (15 cm) */
};

/* 透视行宽插值锚点（96×120 网格：y=0 为远端顶部，y=119 为近端车头前） */
enum {
    GEOM_NEAR_Y = 119,
    GEOM_MID_Y = 60,
    GEOM_FAR_Y = 0,
    GEOM_LINE_W_NEAR_PX = 10,     /* 近端 y=119 处 2 cm 引导线期望像素宽 */
    GEOM_LINE_W_MID_PX = 6,       /* 中端 y=60 处 2 cm 引导线期望像素宽 */
    GEOM_LINE_W_FAR_PX = 3        /* 远端 y=0 处 2 cm 引导线期望像素宽 */
};

/* ==================== 物理里程与图像透视换算 ==================== */

/* 将物理位移 (mm) 换算为右轮等效编码器计数（手推实测 100 mm 约 5375 计数） */
static inline int mygo_mm_to_counts(int mm)
{
    return (int)lroundf(.001f * mm / VM_RIGHT_M_PER_COUNT);
}

/* 估算第 y 行标准 2 cm 白线的期望像素宽度（两段分段线性插值） */
static inline int vision_expected_width(int y)
{
    y = bound(y, GEOM_FAR_Y, GEOM_NEAR_Y);
    if (y >= GEOM_MID_Y) {
        return GEOM_LINE_W_MID_PX +
               ((y - GEOM_MID_Y) * (GEOM_LINE_W_NEAR_PX - GEOM_LINE_W_MID_PX) +
                (GEOM_NEAR_Y - GEOM_MID_Y) / 2) / (GEOM_NEAR_Y - GEOM_MID_Y);
    }
    return GEOM_LINE_W_FAR_PX +
           ((y - GEOM_FAR_Y) * (GEOM_LINE_W_MID_PX - GEOM_LINE_W_FAR_PX) +
            (GEOM_MID_Y - GEOM_FAR_Y) / 2) / (GEOM_MID_Y - GEOM_FAR_Y);
}

/* 第 y 行允许的最小有效引导线宽（兼容远端轻微欠采样，下限 2 px） */
static inline int vision_min_line_width(int y)
{
    int w = vision_expected_width(y) / 2;
    return w < 2 ? 2 : w;
}

/* 第 y 行允许的最大有效单线宽度（兼容斜切、局部扩散与蓝底过渡边缘） */
static inline int vision_max_line_width(int y)
{
    int max_w = vision_expected_width(y) * 2 + 4;
    return max_w > 24 ? 24 : max_w;
}

/* 第 y 行单个 <= 15 cm 印刷元件在 96 列视野中的最大跨度估计 */
static inline int vision_max_component_span(int y)
{
    /* 15 cm / 2 cm = 7.5 倍线宽，取保守上界 [24, 68] px */
    int span = (vision_expected_width(y) * COMPONENT_MAX_SIZE_MM) / TRACK_LINE_WIDTH_MM + 4;
    return bound(span, 24, 68);
}

/* 路口矩形探测框水平半宽：在 y=62..96 附近平滑衔接实车验证过的 19 px */
static inline int vision_box_rx(int y)
{
    int rx = 11 + vision_expected_width(y);
    return bound(rx, 13, 23);
}

/* 路口矩形探测框垂直半高：在 y=62..96 附近平滑衔接实车验证过的 13 px */
static inline int vision_box_ry(int y)
{
    int ry = 7 + (vision_expected_width(y) * 3) / 4;
    return bound(ry, 9, 17);
}

/* 元件外包清除半宽：覆盖 15 cm 印刷元器件外缘（y=92 处约 36 px）用于框外穿透检验 */
static inline int vision_component_outer_rx(int y)
{
    return bound(vision_max_component_span(y) / 2 + 4, 16, 38);
}

/* Axle to ground feature, mm. Hand push 2026-12-03, rows 54..112.
 * Beyond the measured band the far end retains the previous projection slope. */
static inline int vision_ground_range_mm(int row)
{
    static const int range_mm[] = {664, 542, 456, 392, 342, 303, 260, 222, 193, 167, 148, 132, 117};
    row = bound(row, 0, 119);
    int bin = row / 10;
    return range_mm[bin] + (range_mm[bin + 1] - range_mm[bin]) * (row % 10) / (bin == 11 ? 9 : 10);
}

#endif
