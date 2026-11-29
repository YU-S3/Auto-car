/**
 * @file board_camera_config.h
 * @brief 相机 DMA4 帧边界标记中断回调声明（供 user/isr.c 挂载）。
 */
#ifndef MYGO_BOARD_CAMERA_CONFIG_H
#define MYGO_BOARD_CAMERA_CONFIG_H

/* DMA 通道 4 的 CPU0 中断服务函数：在每个 FRAME_VALID 边沿记录高精度毫秒时间戳 */
void board_camera_marker_isr(void);

#endif
