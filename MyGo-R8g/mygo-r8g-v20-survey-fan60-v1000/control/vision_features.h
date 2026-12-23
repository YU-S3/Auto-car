/**
 * @file vision_features.h
 * @brief 多特征轮廓识别与双场（连续两帧 VSYNC 场）视觉恢复接口。
 *
 * 负责在普通窄条纹被印刷元件遮挡、断线或出弯边缘模糊时，结合轮廓扫描与相邻两场图像
 * 进行几何一致性验证，提供高置信度的引导中心与出弯确认。
 */
#ifndef MYGO_VISION_FEATURES_H
#define MYGO_VISION_FEATURES_H

#include "vision.h"

/* 对单帧执行基础巡线 + 轮廓分析，按 edge_mode 搜索出弯长边/遮挡元件，并可选输出图标类别 */
int vision_analyse_features(const Pixel *im, RouteView *v, int edge_mode, int *icon,
                            void (*service)(void));
int vision_analyse(const Pixel *im, RouteView *v, int edge_mode, int *icon,
                   void (*service)(void));

/* 检查图像中是否存在被印刷元件包络覆盖但远端具有连续窄茎的引导线（返回 OBJECT_GUIDE 或 0） */
int vision_component_guide(const Pixel *im, RouteView *v, void (*service)(void));

/* 校验两帧视觉结果在近端与远端横坐标上是否一致（误差 <= 5 像素） */
int vision_agree_on_guide(RouteView a, RouteView b);

/* 利用历史引导坐标尝试断线恢复(proof=5)、边缘恢复(proof=4)或出间隙恢复(proof=6) */
int vision_recover_guide(const Pixel *im, RouteView *v, int near, int far,
                         int leaving, void (*service)(void));

/* 对相邻两场图像执行无先验/弱先验双场配对（贯通茎=7、断线=5、上沿列=8、上沿拟合=9） */
int vision_current_pair(const Pixel *first, const Pixel *second, RouteView *v,
                        void (*service)(void));

#endif
