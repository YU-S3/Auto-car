/**
 * @file board_camera_config.h
 * @brief 相机 DMA4 帧边界标记中断回调声明（供 user/isr.c 挂载）。
 */
#ifndef MYGO_BOARD_CAMERA_CONFIG_H
#define MYGO_BOARD_CAMERA_CONFIG_H

#include "board.h"

/* DMA4 每个 FRAME_VALID 边沿完成一次边界位置锁存。 */
void board_camera_marker_isr(void);

#if MYGO_CAMERA_CONTINUOUS
#define MYGO_CAMERA_BLOCK_INT_PRIO 61
/* DMA5 装载下一块描述符时更新连续环形缓冲的写入进度。 */
void board_camera_block_isr(void);
#endif

#endif
