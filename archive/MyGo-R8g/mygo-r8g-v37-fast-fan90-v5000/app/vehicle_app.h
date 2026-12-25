/**
 * @file vehicle_app.h
 * @brief 车辆双核应用调度入口声明（CPU0 控制主循环 + CPU1 视觉计算主循环）。
 */
#ifndef MYGO_VEHICLE_APP_H
#define MYGO_VEHICLE_APP_H

#include <stdbool.h>
#include <stdint.h>

/* CPU0 主核入口：初始化外设并运行 2/5 ms 惯导/轮速安全闭环与非阻塞视觉邮箱消费 */
void vehicle_app_run(void);

/* CPU1 从核入口：等待 CPU0 外设初始化完成后持续运行相机采集与视觉流水线 */
void vehicle_vision_run(void);

/* 执行单次非阻塞采图、视觉分析与无锁邮箱发布（供 CPU1 主循环与单核主机/仿真测试共用） */
bool vehicle_vision_step(uint32_t now);

#endif
