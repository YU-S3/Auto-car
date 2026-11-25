#ifndef WENJIE_VISION_LINE_H
#define WENJIE_VISION_LINE_H

#include <stdint.h>
#include <stddef.h>

#define LINE_SCANS 36
#define LINE_MAX_W 752
#define LINE_MAX_H 480

typedef enum { LINE_FIXED, LINE_OTSU, LINE_LOCAL } LineThreshold;
typedef enum { LINE_AUTO, LINE_BRIGHT, LINE_DARK } LinePolarity;
typedef enum {
    LINE_OK,
    LINE_SHORT_GAP,
    LINE_BLACK,
    LINE_WHITE,
    LINE_LOW_CONTRAST,
    LINE_NO_ANCHOR,
    LINE_LOST,
    LINE_AMBIGUOUS,
    LINE_LOW_CONFIDENCE,
    LINE_BAD_INPUT,
    LINE_SIDE_EXIT
} LineStatus;
typedef struct {
    LineThreshold method;
    LinePolarity polarity;
    uint8_t fixed;
} LineConfig;
typedef struct {
    int y, left, right;
} LineSpan; /* A measured stripe, inclusive bounds. */
typedef struct {
    float x, y;
} LinePoint;

typedef struct {
    uint64_t frame_id, timestamp_ms;
    int image_valid, path_valid;
    LineStatus status;
    LineThreshold method;
    LinePolarity polarity; /* Tested foreground; confirmed only for a valid path. */
    int threshold;         /* -1 for a spatially varying threshold */
    int local_radius, local_offset, gray_min, gray_max, p01, p99;
    float foreground_fraction, confidence;
    int span_count, missing_scans;
    int exit_x, exit_y, exit_sides; /* With LINE_SIDE_EXIT only. Left bit 1, right bit 2. */
    LineSpan spans[LINE_SCANS];     /* near to far, measured rows only */
    /* Coordinates in pixels, origin top-left. Numeric controls are NAN on loss. */
    LinePoint near_pt, mid_pt, far_pt;
    float lateral_px, lookahead_px, heading_deg, curvature_per_px;
} LineResult;

/* Caller supplies width*height bytes for the mask (values 0 or 255).
 * Input and output buffers must not overlap. Validated sizes 32..752 x 32..480.
 * Returns 1 for a processed frame, including a lost track, 0 for bad arguments.
 * No heap, file, OS, camera or actuator dependencies. */
int line_process(const uint8_t *gray, int width, int height, size_t stride, const LineConfig *cfg,
                 uint64_t frame_id, uint64_t timestamp_ms, uint8_t *mask, LineResult *out);
const char *line_status_name(LineStatus status);
const char *line_method_name(LineThreshold method);
const char *line_polarity_name(LinePolarity polarity);
#endif
