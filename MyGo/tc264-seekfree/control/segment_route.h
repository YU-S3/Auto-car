/**
 * @file segment_route.h
 * @brief Segment-based unified route representation, analytical Euler corners,
 *        onboard two-pass velocity sweep, first-lap length learning, and Flash packing.
 */
#ifndef MYGO_SEGMENT_ROUTE_H
#define MYGO_SEGMENT_ROUTE_H

#include <stdint.h>
#include "route_plan.h"

enum SegmentDistSource {
    SEG_DIST_UNKNOWN = 0,    /* No prior distance: conservative visual explore turn */
    SEG_DIST_PHOTO_EST = 1,  /* Rough photo-ratio distance prior */
    SEG_DIST_LEARNED = 2,    /* Measured on first explore lap and stored in Flash */
    SEG_DIST_SURVEYED = 3    /* Bench/overhead surveyed leg length */
};

enum {
    SEGMENT_ROUTE_MAX = 48,
    SEGMENT_DEFAULT_COUNT = 23,
    SEGMENT_DEFAULT_RADIUS_MM = 190,
    SEGMENT_WINDOW_UNKNOWN_MM = 0,
    SEGMENT_WINDOW_EST_MM = 180,
    SEGMENT_WINDOW_LEARNED_MM = 60,
    SEGMENT_PACK_MAGIC = 0x4D594731u, /* "MYG1" */
    SEGMENT_PACK_VERSION = 1u
};

typedef struct {
    uint8_t action;            /* enum RouteAction (STRAIGHT/LEFT/RIGHT/STOP) */
    uint8_t expected_ports;    /* Junction port mask */
    uint8_t seg_flags;         /* enum RouteSegFlags */
    uint8_t dist_source;       /* enum SegmentDistSource */
    int16_t length_mm;         /* Corner-apex to corner-apex physical length (mm) */
    int16_t window_mm;         /* Relocalization/trigger half-window (mm), 0=unbounded */
    int16_t turn_radius_mm;    /* Auto-trimmed Euler half-tangent distance (mm) */
    int16_t corner_speed_mm_s; /* Planned apex corner speed (mm/s, scaled) */
    int32_t exit_heading_mdeg; /* Standard orthogonal exit heading relative to start */
} RouteSegment;

typedef struct {
    RouteSegment segments[SEGMENT_ROUTE_MAX];
    int count;
    int active_idx;
    int learned_mask_count;
    int16_t entry_speed_mm_s[SEGMENT_ROUTE_MAX];
    int speed_scale_permille;
    uint8_t map_dirty;
    uint8_t loaded_from_flash;
} SegmentRoute;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t count;
    RouteSegment segments[SEGMENT_ROUTE_MAX];
    uint32_t crc32;
} SegmentRoutePack;

extern const RouteSegment MYGO_DEFAULT_SEGMENTS[SEGMENT_DEFAULT_COUNT];

/* Initialize route from template; use_known_lengths=0 forces cold-start explore mode. */
void segment_route_init(SegmentRoute *r, const RouteSegment *src, int count,
                        int use_known_lengths, int speed_scale_permille);

/* Trim Euler turn radii to neighboring legs and run onboard forward/backward speed sweep. */
void segment_route_plan_speeds(SegmentRoute *r, float lateral_mps2,
                               float accel_mps2, float brake_mps2, float cruise_mps);

/* Analytical 90-deg Euler spiral (22% linear ramp) at arc distance s_in_arc_mm. */
void segment_route_eval_arc(const RouteSegment *seg, float s_in_arc_mm,
                            float *arc_len_mm, float *curvature_rad_m,
                            float *heading_offset_rad);

/* Record first-lap measured apex-to-apex distance and promote segment to SEG_DIST_LEARNED. */
int segment_route_record_length(SegmentRoute *r, int seg_idx, int measured_mm);

/* Return 1 if all non-STOP segments have measured/surveyed distances. */
int segment_route_all_known(const SegmentRoute *r);

/* Deterministic CRC32 + Flash serialization helpers. */
uint32_t segment_route_crc32(const void *data, uint32_t bytes);
uint32_t segment_route_pack(const SegmentRoute *r, SegmentRoutePack *pack);
int segment_route_unpack(SegmentRoute *r, const SegmentRoutePack *pack,
                         const RouteSegment *expected_topology, int expected_count,
                         int speed_scale_permille);

#endif
