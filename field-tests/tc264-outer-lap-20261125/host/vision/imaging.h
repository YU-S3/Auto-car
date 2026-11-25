#ifndef VISION_PC_IMAGING_H
#define VISION_PC_IMAGING_H
#include <stdint.h>
#include <wchar.h>
int imaging_open(void);
void imaging_close(void);
int load_gray(const wchar_t *path, uint8_t **pixels, int *width, int *height);
int save_png(const wchar_t *path, const uint8_t *pixels, int width, int height, int channels);
#endif
