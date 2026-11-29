/**
 * @file vehicle_app.h
 * @brief 车辆应用主调度入口声明（由 CPU0 core0_main 调用）。
 */
#ifndef MYGO_VEHICLE_APP_H
#define MYGO_VEHICLE_APP_H

/* 启动外设初始化并运行 5 ms 轮速控制与 55 ms 视觉决策主循环（到达终点或故障后保持停机） */
void vehicle_app_run(void);

#endif
