#ifndef MYGO_BOARD_H
#define MYGO_BOARD_H

#include <stdbool.h>
#include <stdint.h>

enum { BOARD_FRAME_WIDTH = 96, BOARD_FRAME_HEIGHT = 120,
       BOARD_FRAME_BYTES = BOARD_FRAME_WIDTH * BOARD_FRAME_HEIGHT };

bool board_io_init(void);
uint32_t board_now_ms(void);
bool board_key_pressed(void);
int board_battery_cv(void);
/* The forward direction is positive on both wheels. */
void board_encoder_delta(int delta[2]);
/* Returns true only for a complete new sample. */
bool board_imu_sample(int accel_mg[3], int gyro_cdps[3]);

bool board_camera_init(void);
bool board_camera_take(uint8_t frame[BOARD_FRAME_BYTES],
                       uint8_t next_frame[BOARD_FRAME_BYTES], bool *has_next,
                       uint32_t *sequence, uint32_t *completed_ms);

bool board_drive_init(void);
void board_drive_cut(void);
void board_wheels_off(void);
/* Forward wheel and fan commands in permille. */
bool board_drive_apply(int left_permille, int right_permille, int fan_permille);
bool board_fan_signal_ok(void);
bool board_drive_expired(void);
void board_drive_guard_isr(void);

void board_display_init(void);
void board_display_status(const char *status, unsigned fault);

#endif
