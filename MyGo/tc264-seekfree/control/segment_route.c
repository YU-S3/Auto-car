/**
 * @file segment_route.c
 * @brief Unified segment-based route planner: Euler spiral geometry, onboard
 *        two-pass speed profile, first-lap learning, and CRC32 Flash packing.
 */
#include "segment_route.h"
#include "control_math.h"
#include <math.h>
#include <string.h>

/* Surveyed 24-marker 22-bend route (LLLRLLLLLRRLLRLRRRLLLL -> STOP 2556 mm). */
const RouteSegment MYGO_DEFAULT_SEGMENTS[SEGMENT_DEFAULT_COUNT] = {
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, SEG_DIST_SURVEYED, 1633, SEGMENT_WINDOW_LEARNED_MM, SEGMENT_DEFAULT_RADIUS_MM, 1120,  90000 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, SEG_DIST_SURVEYED, 1865, SEGMENT_WINDOW_LEARNED_MM, SEGMENT_DEFAULT_RADIUS_MM, 1120, 180000 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, SEG_DIST_SURVEYED,  830, SEGMENT_WINDOW_LEARNED_MM, SEGMENT_DEFAULT_RADIUS_MM, 1120, 270000 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, SEG_DIST_SURVEYED,  800, SEGMENT_WINDOW_LEARNED_MM, SEGMENT_DEFAULT_RADIUS_MM, 1120, 180000 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, SEG_DIST_SURVEYED, 1210, SEGMENT_WINDOW_LEARNED_MM, SEGMENT_DEFAULT_RADIUS_MM, 1120, 270000 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, SEG_DIST_SURVEYED,  476, SEGMENT_WINDOW_LEARNED_MM, SEGMENT_DEFAULT_RADIUS_MM, 1120,      0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, SEG_DIST_SURVEYED, 1592, SEGMENT_WINDOW_LEARNED_MM, SEGMENT_DEFAULT_RADIUS_MM, 1120,  90000 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, SEG_DIST_SURVEYED, 1065, SEGMENT_WINDOW_LEARNED_MM, SEGMENT_DEFAULT_RADIUS_MM, 1120, 180000 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, SEG_DIST_SURVEYED,  903, SEGMENT_WINDOW_LEARNED_MM, SEGMENT_DEFAULT_RADIUS_MM, 1120, 270000 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, SEG_DIST_SURVEYED,  589, SEGMENT_WINDOW_LEARNED_MM, SEGMENT_DEFAULT_RADIUS_MM, 1120, 180000 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, SEG_DIST_SURVEYED,  689, SEGMENT_WINDOW_LEARNED_MM, SEGMENT_DEFAULT_RADIUS_MM, 1120,  90000 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, SEG_DIST_SURVEYED,  800, SEGMENT_WINDOW_LEARNED_MM, SEGMENT_DEFAULT_RADIUS_MM, 1120, 180000 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, SEG_DIST_SURVEYED,  461, SEGMENT_WINDOW_LEARNED_MM, SEGMENT_DEFAULT_RADIUS_MM, 1120, 270000 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, SEG_DIST_SURVEYED,  545, SEGMENT_WINDOW_LEARNED_MM, SEGMENT_DEFAULT_RADIUS_MM, 1120, 180000 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, SEG_DIST_SURVEYED,  426, SEGMENT_WINDOW_LEARNED_MM, SEGMENT_DEFAULT_RADIUS_MM, 1120, 270000 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, SEG_DIST_SURVEYED,  540, SEGMENT_WINDOW_LEARNED_MM, SEGMENT_DEFAULT_RADIUS_MM, 1120, 180000 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, SEG_DIST_SURVEYED,  880, SEGMENT_WINDOW_LEARNED_MM, SEGMENT_DEFAULT_RADIUS_MM, 1120,  90000 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, SEG_DIST_SURVEYED,  540, SEGMENT_WINDOW_LEARNED_MM, SEGMENT_DEFAULT_RADIUS_MM, 1120,      0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, SEG_DIST_SURVEYED,  795, SEGMENT_WINDOW_LEARNED_MM, SEGMENT_DEFAULT_RADIUS_MM, 1120,  90000 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, SEG_DIST_SURVEYED,  545, SEGMENT_WINDOW_LEARNED_MM, SEGMENT_DEFAULT_RADIUS_MM, 1120, 180000 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, SEG_DIST_SURVEYED, 1177, SEGMENT_WINDOW_LEARNED_MM, SEGMENT_DEFAULT_RADIUS_MM, 1120, 270000 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, SEG_DIST_SURVEYED, 1865, SEGMENT_WINDOW_LEARNED_MM, SEGMENT_DEFAULT_RADIUS_MM, 1120,      0 },
    { ROUTE_STOP,  0,                      SEG_NONE, SEG_DIST_SURVEYED, 2556, SEGMENT_WINDOW_LEARNED_MM, 0,                         80,      0 }
};

/* Integral of Euler 90-deg spiral with 22% linear ramp: L_arc / tangent_mm = 1.63816835 */
static const float EULER_RAMP = 0.22f;
static const float EULER_ARC_OVER_TANGENT = 1.63816835f;
static const float HALF_PI_F = 1.57079633f;

static float seg_clipf(float v, float lo, float hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

static int segment_turn_sign(const RouteSegment *seg)
{
    if (!seg) return 0;
    if (seg->action == ROUTE_LEFT) return 1;
    if (seg->action == ROUTE_RIGHT) return -1;
    return 0;
}

static void refresh_learned_count(SegmentRoute *r)
{
    int n = 0;
    for (int i = 0; i < r->count; ++i) {
        if (r->segments[i].action == ROUTE_STOP ||
            r->segments[i].dist_source >= SEG_DIST_LEARNED) {
            ++n;
        }
    }
    r->learned_mask_count = n;
}

void segment_route_init(SegmentRoute *r, const RouteSegment *src, int count,
                        int use_known_lengths, int speed_scale_permille)
{
    memset(r, 0, sizeof(*r));
    if (!src || count <= 0) return;
    if (count > SEGMENT_ROUTE_MAX) count = SEGMENT_ROUTE_MAX;
    r->count = count;
    r->speed_scale_permille = bound(speed_scale_permille, 200, 1000);
    for (int i = 0; i < count; ++i) {
        r->segments[i] = src[i];
        if (!use_known_lengths && src[i].action != ROUTE_STOP) {
            r->segments[i].dist_source = SEG_DIST_UNKNOWN;
            r->segments[i].length_mm = 0;
            r->segments[i].window_mm = SEGMENT_WINDOW_UNKNOWN_MM;
        }
        if (r->segments[i].turn_radius_mm <= 0 && segment_turn_sign(&r->segments[i]) != 0) {
            r->segments[i].turn_radius_mm = SEGMENT_DEFAULT_RADIUS_MM;
        }
    }
    refresh_learned_count(r);
}

void segment_route_plan_speeds(SegmentRoute *r, float lateral_mps2,
                               float accel_mps2, float brake_mps2, float cruise_mps)
{
    if (!r || r->count <= 0) return;
    const float scale = 0.001f * (float)bound(r->speed_scale_permille, 200, 1000);
    const float v_cruise = seg_clipf(cruise_mps * scale, 0.30f, 5.0f);
    const float lat_lim = lateral_mps2 > 0.5f ? lateral_mps2 : 8.0f;
    const float acc_lim = accel_mps2 > 0.2f ? accel_mps2 : 3.0f;
    const float brk_lim = brake_mps2 > 0.2f ? brake_mps2 : 4.0f;

    /* 1. Trim tangent distance to available neighboring legs and compute corner speed cap. */
    float apex_speed[SEGMENT_ROUTE_MAX];
    for (int i = 0; i < r->count; ++i) {
        RouteSegment *seg = &r->segments[i];
        if (seg->action == ROUTE_STOP) {
            seg->turn_radius_mm = 0;
            seg->corner_speed_mm_s = 80;
            apex_speed[i] = 0.08f;
            continue;
        }
        if (segment_turn_sign(seg) == 0) {
            seg->turn_radius_mm = 0;
            seg->corner_speed_mm_s = (int16_t)(v_cruise * 1000.f);
            apex_speed[i] = v_cruise;
            continue;
        }
        float rad_mm = (float)(seg->turn_radius_mm > 0 ? seg->turn_radius_mm : SEGMENT_DEFAULT_RADIUS_MM);
        if (seg->dist_source >= SEG_DIST_PHOTO_EST && seg->length_mm > 60) {
            const float cap = 0.48f * (float)seg->length_mm;
            if (rad_mm > cap) rad_mm = cap;
        }
        if (i + 1 < r->count && r->segments[i + 1].dist_source >= SEG_DIST_PHOTO_EST &&
            r->segments[i + 1].length_mm > 60) {
            const float cap_next = 0.48f * (float)r->segments[i + 1].length_mm;
            if (rad_mm > cap_next) rad_mm = cap_next;
        }
        if (rad_mm < 60.f) rad_mm = 60.f;
        seg->turn_radius_mm = (int16_t)(rad_mm + 0.5f);

        float v_corner;
        if (seg->dist_source < SEG_DIST_LEARNED) {
            /* Conservative explore turn speed so visual & IMU bounds are never overrun. */
            v_corner = 0.650f;
        } else {
            const float arc_m = 0.001f * rad_mm * EULER_ARC_OVER_TANGENT;
            const float kappa_max = HALF_PI_F / ((1.0f - EULER_RAMP) * arc_m);
            const float v_lat = sqrtf(lat_lim / (kappa_max > 0.1f ? kappa_max : 0.1f));
            const float v_field = 1.12f * scale;
            v_corner = seg_clipf(v_lat < v_field ? v_lat : v_field, 0.45f, v_cruise);
        }
        seg->corner_speed_mm_s = (int16_t)(v_corner * 1000.f + 0.5f);
        apex_speed[i] = v_corner;
    }

    /* 2. Backward braking sweep from STOP/corners to compute safe leg entry speed. */
    float entry[SEGMENT_ROUTE_MAX];
    for (int i = 0; i < r->count; ++i) {
        entry[i] = i == 0 ? 0.50f : apex_speed[i - 1];
        if (entry[i] > v_cruise) entry[i] = v_cruise;
    }
    for (int pass = 0; pass < 2; ++pass) {
        for (int i = r->count - 1; i >= 0; --i) {
            const RouteSegment *seg = &r->segments[i];
            if (seg->dist_source < SEG_DIST_PHOTO_EST || seg->length_mm <= 0) {
                entry[i] = entry[i] < apex_speed[i] ? entry[i] : apex_speed[i];
                continue;
            }
            const float leg_m = 0.001f * (float)seg->length_mm;
            const float v_end = apex_speed[i];
            const float v_brk = sqrtf(v_end * v_end + 2.0f * brk_lim * leg_m);
            if (entry[i] > v_brk) entry[i] = v_brk;
            if (i > 0 && apex_speed[i - 1] > v_brk) {
                apex_speed[i - 1] = v_brk;
                r->segments[i - 1].corner_speed_mm_s = (int16_t)(apex_speed[i - 1] * 1000.f + 0.5f);
            }
        }
        for (int i = 0; i < r->count - 1; ++i) {
            const RouteSegment *seg = &r->segments[i];
            if (seg->dist_source < SEG_DIST_PHOTO_EST || seg->length_mm <= 0) continue;
            const float leg_m = 0.001f * (float)seg->length_mm;
            const float v_acc = sqrtf(entry[i] * entry[i] + 2.0f * acc_lim * leg_m);
            if (apex_speed[i] > v_acc) {
                apex_speed[i] = v_acc;
                r->segments[i].corner_speed_mm_s = (int16_t)(apex_speed[i] * 1000.f + 0.5f);
            }
            if (entry[i + 1] > apex_speed[i]) entry[i + 1] = apex_speed[i];
        }
    }
    for (int i = 0; i < r->count; ++i) {
        r->entry_speed_mm_s[i] = (int16_t)(entry[i] * 1000.f + 0.5f);
    }
}

void segment_route_eval_arc(const RouteSegment *seg, float s_in_arc_mm,
                            float *arc_len_mm, float *curvature_rad_m,
                            float *heading_offset_rad)
{
    const int sign = segment_turn_sign(seg);
    const float rad_mm = (seg && seg->turn_radius_mm > 0)
                         ? (float)seg->turn_radius_mm : (float)SEGMENT_DEFAULT_RADIUS_MM;
    const float l_arc = rad_mm * EULER_ARC_OVER_TANGENT;
    if (arc_len_mm) *arc_len_mm = l_arc;
    if (!sign || l_arc <= 1.f) {
        if (curvature_rad_m) *curvature_rad_m = 0.f;
        if (heading_offset_rad) *heading_offset_rad = 0.f;
        return;
    }

    const float t = seg_clipf(s_in_arc_mm / l_arc, 0.f, 1.f);
    const float span = 1.f - EULER_RAMP;
    float weight = 1.f;
    if (t < EULER_RAMP) weight = t / EULER_RAMP;
    else if (t > span) weight = (1.f - t) / EULER_RAMP;

    float phi_unit = 0.f;
    if (t <= EULER_RAMP) {
        phi_unit = (t * t) / (2.f * EULER_RAMP * span);
    } else if (t <= span) {
        phi_unit = (t - 0.5f * EULER_RAMP) / span;
    } else {
        const float u = 1.f - t;
        phi_unit = 1.f - (u * u) / (2.f * EULER_RAMP * span);
    }

    if (curvature_rad_m) {
        *curvature_rad_m = (float)sign * (HALF_PI_F * weight) / (span * 0.001f * l_arc);
    }
    if (heading_offset_rad) {
        *heading_offset_rad = (float)sign * HALF_PI_F * phi_unit;
    }
}

int segment_route_record_length(SegmentRoute *r, int seg_idx, int measured_mm)
{
    if (!r || seg_idx < 0 || seg_idx >= r->count) return 0;
    if (measured_mm < 150 || measured_mm > 15000) return 0;
    RouteSegment *seg = &r->segments[seg_idx];
    if (seg->dist_source == SEG_DIST_SURVEYED) return 0;
    seg->length_mm = (int16_t)measured_mm;
    seg->dist_source = SEG_DIST_LEARNED;
    seg->window_mm = SEGMENT_WINDOW_LEARNED_MM;
    r->map_dirty = 1u;
    refresh_learned_count(r);
    return 1;
}

int segment_route_all_known(const SegmentRoute *r)
{
    if (!r || r->count <= 0) return 0;
    return r->learned_mask_count == r->count;
}

uint32_t segment_route_crc32(const void *data, uint32_t bytes)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < bytes; ++i) {
        crc ^= p[i];
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
        }
    }
    return crc ^ 0xFFFFFFFFu;
}

uint32_t segment_route_pack(const SegmentRoute *r, SegmentRoutePack *pack)
{
    if (!r || !pack || r->count <= 0 || r->count > SEGMENT_ROUTE_MAX) return 0u;
    memset(pack, 0, sizeof(*pack));
    pack->magic = SEGMENT_PACK_MAGIC;
    pack->version = SEGMENT_PACK_VERSION;
    pack->count = (uint16_t)r->count;
    for (int i = 0; i < r->count; ++i) {
        pack->segments[i] = r->segments[i];
    }
    pack->crc32 = segment_route_crc32(pack, (uint32_t)(sizeof(*pack) - sizeof(pack->crc32)));
    return (uint32_t)sizeof(*pack);
}

int segment_route_unpack(SegmentRoute *r, const SegmentRoutePack *pack,
                         const RouteSegment *expected_topology, int expected_count,
                         int speed_scale_permille)
{
    if (!r || !pack || pack->magic != SEGMENT_PACK_MAGIC ||
        pack->version != SEGMENT_PACK_VERSION ||
        pack->count == 0u || pack->count > SEGMENT_ROUTE_MAX) {
        return 0;
    }
    const uint32_t actual_crc = segment_route_crc32(
        pack, (uint32_t)(sizeof(*pack) - sizeof(pack->crc32)));
    if (actual_crc != pack->crc32) return 0;
    if (expected_topology && expected_count > 0) {
        if ((int)pack->count != expected_count) return 0;
        for (int i = 0; i < expected_count; ++i) {
            if (pack->segments[i].action != expected_topology[i].action ||
                pack->segments[i].expected_ports != expected_topology[i].expected_ports) {
                return 0;
            }
        }
    }
    memset(r, 0, sizeof(*r));
    r->count = (int)pack->count;
    r->speed_scale_permille = bound(speed_scale_permille, 200, 1000);
    for (int i = 0; i < r->count; ++i) {
        r->segments[i] = pack->segments[i];
        if (r->segments[i].action != ROUTE_STOP &&
            (r->segments[i].length_mm < 150 || r->segments[i].length_mm > 15000)) {
            r->segments[i].dist_source = SEG_DIST_UNKNOWN;
            r->segments[i].length_mm = 0;
            r->segments[i].window_mm = SEGMENT_WINDOW_UNKNOWN_MM;
        }
    }
    r->loaded_from_flash = 1u;
    refresh_learned_count(r);
    return 1;
}
