/**
 * @file vision.h
 * @brief 单帧灰度图巡线、三带抗反光分割、抗元器件中线拟合与通用四方向路口识别接口（96×120 网格）。
 *
 * 图像坐标系约定：行 y=0 为图像顶部（远端），y=119 为图像底部（靠近车头）；
 * 列 x=0..95 从左到右，直道巡航参考中心为 STRAIGHT_CENTRE_X (45)。
 */
#ifndef MYGO_ROUTE_VISION_H
#define MYGO_ROUTE_VISION_H

#include "control_math.h"

/* ==================== 图像网格与视觉标志枚举 ==================== */
enum { WIDTH=96, HEIGHT=120, STRAIGHT_CENTRE_X=45 }; /* 图像尺寸及实测直道中心列 */
enum { OBJECT_GUIDE=2, MATCHING_FIELDS=3 };          /* paired_edges 标志：单场元件包络/双场匹配出弯 */

typedef unsigned char Pixel;

/* 单帧视觉提取结果 */
typedef struct {
    int valid;      /* 有效等级：0 无效，1 常规连续白线，2 局部/恢复引导，3 双场贯通茎，4 双场上沿拟合，5 断线恢复，6 元件窄茎 */
    int near_x;     /* 近端中心列 (y=88..109) */
    int far_x;      /* 远端中心列 (y=48..70) 或拟合参考列 */
    int elbow_y;    /* 检测到的左拐角行号；<0 表示未检测到 */
    int side_y;     /* 首次检测到左横臂/岔口的行号；<0 表示无 */
    int diode_y;    /* 检测到的二极管三角形底边行号；<0 表示无 */
    int threshold;  /* 本帧自适应二值化阈值 (256 表示对比度不足) */
    int support;    /* 中远近有效跟踪行数 (y=50..110) */
} RouteView;

/* 出弯线参考列 (y=98, y=58) 及两端实测支撑行数。
 * far_support=0 表示无有效出线；near_support=0 时 near_x 为远端外推，可能超出图像。 */
typedef struct {
    int near_x, far_x, far_support, near_support;
    int global_axis; /* Far axis independently fitted across the width. */
} ExitStripe;

enum { PAIRED_GAP=5, COMPONENT_STEM=6, PAIRED_FAR=7 };
/* Two adjacent fields support the same remote axis. near_x is a projection. */
ExitStripe vision_paired_far_axis(const Pixel *previous,const Pixel *current,const int current_thresholds[3]);
enum { FIND_EXIT=1, FIND_COMPONENT=2, FIND_FAR_ONLY=4 }; /* vision_analyse 的搜索模式位掩码 */

/* 路口四方向出线端口掩码 */
enum {
    PORT_DOWN  = 1, /* 下方来路端口 */
    PORT_LEFT  = 2, /* 左侧出线端口 */
    PORT_UP    = 4, /* 上方直行端口 */
    PORT_RIGHT = 8  /* 右侧出线端口 */
};

/* 四方向路口检测结果（供照片路线识别弯口、十字/T 型分支及测距） */
typedef struct {
    int detected;    /* 1=检测到有效左/右分支或拐点；0=无有效路口 */
    int cx;          /* 路口基准像素中心列 */
    int cy;          /* 路口拐点/十字交叉特征行号 */
    int ports;       /* 四边出线端口掩码 (PORT_DOWN | PORT_LEFT | PORT_UP | PORT_RIGHT) */
    int arm_left;    /* 候选行处向左延伸白臂像素宽 */
    int arm_right;   /* 候选行处向右延伸白臂像素宽 */
    int confidence;  /* 置信度评分 (0..100) */
    int clear_ports;  /* 框外已观察且确认无白线的端口；未置位表示未知或有路 */
#if MYGO_FAST_ROUTE
    int elbow_range_mm; /* Local horizontal-arm projection, zero if unconfirmed. */
#endif
} JunctionView;

/* ==================== 公共视觉原语与单帧入口 ==================== */

/* 判断当前视图是否为满足全速直道巡航条件的可靠引导线 */
int cruise_stripe(RouteView v);

/* 基于图像直方图计算自适应黑白分割阈值（返回 256 表示对比度不足） */
int vision_adaptive_cut(const Pixel *im);

/* 计算远/中/近三带自适应二值化阈值（抑制近端反光与大元件拉偏远端阈值） */
void vision_band_thresholds(const Pixel *im, int thresh[3]);
/* 一次性计算全图与三带阈值，供同一帧的多个特征提取通道共享复用 */
int vision_frame_thresholds(const Pixel *im, int thresh[3]);
RouteView vision_route_thresholds(const Pixel *im, int far_only, const int thresh[3], int global,
                                  void (*service)(void));
/* 基于三带复用阈值与起始扫描行 far_row 执行四方向路口与臂延伸检测 */
JunctionView vision_junction_thresholds(const Pixel *im, const RouteView *v, const int thresh[3],
                                        int far_row, void (*service)(void));
ExitStripe vision_exit_for_view(const Pixel *im,int near_hint,int far_hint,const int th[3],const RouteView *view);
ExitStripe vision_exit_stripe_thresholds(const Pixel *im, int near_hint, int far_hint, const int thresh[3]);

/* 查询第 y 行对应的自适应分割阈值 */
int vision_row_threshold(const int thresh[3], int y);

/* 结合行宽先验与局部对比度过滤，使用确定性整数 RANSAC + 加权最小二乘拟合主轴中线 */
int vision_fit_centerline(const Pixel *im, const int thresh[3],
                          int *near_x, int *far_x, int *support_out,
                          void (*service)(void));

/* 带远端优先模式开关的中线拟合（far_only!=0 时优先用远端主轴外推并过滤近端断续干扰） */
int vision_fit_centerline_opts(const Pixel *im, const int thresh[3], int far_only,
                               int *near_x, int *far_x, int *support_out,
                               void (*service)(void));

/* 在 near_hint (y=98) 与 far_hint (y=58) 定义的走廊内，自远向近验证出弯引导线。 */
ExitStripe vision_exit_stripe(const Pixel *im, int near_hint, int far_hint);

/* 通用四方向路口/拐点检测（含自适应矩形框、框外臂延伸验证及元件邻域检查） */
JunctionView vision_detect_junction(const Pixel *im, const RouteView *v,
                                    void (*service)(void));

/* 判断行内指定列是否亮于阈值 */
int vision_stripe(const Pixel *row, int x, int t);

/* 计算 (x, y) 处亮条纹的总宽度及左右延伸长度 */
int vision_width_at(const Pixel *im, int y, int x, int t, int *left, int *right);

/* 带远端优先模式与轮速服务回调的单帧视觉分析（far_only!=0 适用于出弯后远端寻线锁定窗） */
RouteView route_view_guided(const Pixel *im, int far_only, void (*service)(void));

/* 带轮速服务回调的单帧视觉分析（耗时扫描期间可传入调度回调） */
RouteView route_view_serviced(const Pixel *im, void (*service)(void));

/* 标准单帧视觉分析入口（无回调） */
RouteView route_view(const Pixel *im);

#endif
