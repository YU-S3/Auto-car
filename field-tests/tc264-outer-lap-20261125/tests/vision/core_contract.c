#include "line.h"
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

/* Exercise the camera-style row padding that PNG decoders normally remove. */
static uint8_t padded[(LINE_MAX_W + 1) * LINE_MAX_H];
static uint8_t packed[LINE_MAX_W * LINE_MAX_H];
static uint8_t mask_a[LINE_MAX_W * LINE_MAX_H + 2];
static uint8_t mask_b[LINE_MAX_W * LINE_MAX_H + 2];

static void check_size(int w, int h) {
    int stride = w + 1;
    size_t count = (size_t)w * h;
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            uint8_t value = (x >= w / 2 - w / 24 && x <= w / 2 + w / 24) ? 26 : 8;
            packed[y * w + x] = padded[y * stride + x] = value;
        }
        padded[y * stride + w] = 255;
    }
    mask_a[0] = mask_b[0] = mask_a[count + 1] = mask_b[count + 1] = 73;
    for (int m = LINE_FIXED; m <= LINE_LOCAL; m++) {
        LineConfig cfg = {(LineThreshold)m, LINE_AUTO, 15};
        LineResult a, b;
        assert(line_process(packed, w, h, w, &cfg, 42, 1033, mask_a + 1, &a));
        assert(line_process(padded, w, h, stride, &cfg, 42, 1033, mask_b + 1, &b));
        assert(a.path_valid && b.path_valid && a.status == b.status);
        assert(a.frame_id == 42 && b.timestamp_ms == 1033);
        assert(a.gray_max == 26 && b.gray_max == 26);
        assert(a.near_pt.x == b.near_pt.x && a.heading_deg == b.heading_deg);
        assert(memcmp(mask_a + 1, mask_b + 1, count) == 0);
        assert(mask_a[0] == 73 && mask_b[0] == 73 && mask_a[count + 1] == 73 && mask_b[count + 1] == 73);
        assert(!line_process(padded, w, h, w - 1, &cfg, 43, 1073, mask_b + 1, &b));
        assert(b.status == LINE_BAD_INPUT && !b.path_valid && !b.image_valid);
        assert(b.frame_id == 43 && b.timestamp_ms == 1073 && isnan(b.near_pt.x) && isnan(b.heading_deg));
    }
}

int main(void) {
    check_size(32, 32);
    check_size(188, 120);
    check_size(LINE_MAX_W, LINE_MAX_H);
    return 0;
}
