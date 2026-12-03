#ifndef TURN_PATH_H
#define TURN_PATH_H

#include <float.h>
#include <math.h>

#define TURN_PATH_HALF_PI_RAD 1.57079632679489661923f
#define TURN_PATH_SAFE_RADIUS_MIN_MM 100.0f
#define TURN_PATH_SAFE_RADIUS_MAX_MM 160.0f
#define TURN_PATH_MAX_CUTOFF_MM 50.0f

typedef struct
{
    int direction;
    float lead_mm;
    float length_mm;
    float cutoff_mm;
    float peak_curvature_per_mm;
    float ramp_length_mm;
    float arc_length_mm;
    float ramp_x_mm;
    float ramp_y_mm;
    float ramp_yaw_rad;
} TurnPath;

typedef struct
{
    float x_mm;
    float y_mm;
    float yaw_rad;
    float curvature_per_mm;
} TurnPathSample;

static inline int turn_path_finite(float value)
{
    return value >= -FLT_MAX && value <= FLT_MAX;
}

/* The entry ramp has heading yaw*t^2 for normalized distance t in [0, 1].
 * Integrate the sine and cosine Taylor series term by term. The ramp heading
 * is at most pi/4, where the first omitted terms are below 4e-9.
 */
static inline void turn_path_ramp_displacement(float distance, float yaw,
                                               float *x, float *y)
{
    const float a2 = yaw * yaw;
    *x = distance * (1.0f + a2 * (-1.0f / 10.0f + a2 * (1.0f / 216.0f
                      + a2 * (-1.0f / 9360.0f + a2 / 685440.0f))));
    *y = distance * yaw * (1.0f / 3.0f + a2 * (-1.0f / 42.0f
                      + a2 * (1.0f / 1320.0f - a2 / 75600.0f
                              + a2 * a2 / 6894720.0f)));
}

/* Unsigned first half in the entry frame. The circular arc's chord has
 * length distance*sinc(half_angle) and points along its middle heading.
 */
static inline TurnPathSample turn_path_first_half(const TurnPath *path,
                                                  float distance)
{
    TurnPathSample sample;
    if (distance <= path->ramp_length_mm)
    {
        const float fraction = distance / path->ramp_length_mm;
        sample.curvature_per_mm = path->peak_curvature_per_mm * fraction;
        sample.yaw_rad = path->ramp_yaw_rad * fraction * fraction;
        turn_path_ramp_displacement(distance, sample.yaw_rad,
                                    &sample.x_mm, &sample.y_mm);
    }
    else
    {
        const float arc_distance = distance - path->ramp_length_mm;
        const float half_angle = 0.5f * path->peak_curvature_per_mm * arc_distance;
        const float a2 = half_angle * half_angle;
        const float sinc = 1.0f + a2 * (-1.0f / 6.0f + a2 * (1.0f / 120.0f
                                       - a2 / 5040.0f));
        const float chord = arc_distance * sinc;
        const float chord_yaw = path->ramp_yaw_rad + half_angle;
        sample.curvature_per_mm = path->peak_curvature_per_mm;
        sample.yaw_rad = chord_yaw + half_angle;
        sample.x_mm = path->ramp_x_mm + chord * cosf(chord_yaw);
        sample.y_mm = path->ramp_y_mm + chord * sinf(chord_yaw);
    }
    return sample;
}

/* Build the geometry of a symmetric 90-degree turn for shadow diagnostics.
 * Direction must be +1 or -1 in the route's yaw convention. Radius and ramp
 * length must be positive, with ramp_length_mm <= (pi/2)*radius_mm. Equality
 * gives a triangular curvature profile with zero constant-curvature length.
 * Lead is the setback from the corner to the entry (also the outgoing run
 * from the corner to the exit). Cutoff is the maximum shortest distance from
 * the curve to the two straight centerline rays, attained at mid-turn.
 * Returns 1 on success, or 0 with the output cleared on failure.
 */
static inline int turn_path_build(TurnPath *path, int direction,
                                  float radius_mm, float ramp_length_mm)
{
    const TurnPath empty = {0};
    TurnPath candidate = {0};
    TurnPathSample middle;
    float ramp_angle;

    if (!path)
        return 0;
    *path = empty;
    if ((direction != -1 && direction != 1) ||
        !turn_path_finite(radius_mm) || radius_mm <= 0.0f ||
        !turn_path_finite(ramp_length_mm) || ramp_length_mm <= 0.0f)
        return 0;

    ramp_angle = ramp_length_mm / radius_mm;
    if (!(ramp_angle > 0.0f && ramp_angle <= TURN_PATH_HALF_PI_RAD))
        return 0;

    candidate.direction = direction;
    candidate.peak_curvature_per_mm = 1.0f / radius_mm;
    candidate.ramp_length_mm = ramp_length_mm;
    candidate.ramp_yaw_rad = 0.5f * ramp_angle;
    candidate.arc_length_mm = radius_mm * (TURN_PATH_HALF_PI_RAD - ramp_angle);
    candidate.length_mm = 2.0f * ramp_length_mm + candidate.arc_length_mm;
    if (!turn_path_finite(candidate.peak_curvature_per_mm) ||
        candidate.peak_curvature_per_mm <= 0.0f || candidate.ramp_yaw_rad <= 0.0f ||
        !turn_path_finite(candidate.length_mm))
        return 0;

    turn_path_ramp_displacement(ramp_length_mm, candidate.ramp_yaw_rad,
                                &candidate.ramp_x_mm, &candidate.ramp_y_mm);
    middle = turn_path_first_half(&candidate, 0.5f * candidate.length_mm);
    candidate.lead_mm = middle.x_mm + middle.y_mm;
    candidate.cutoff_mm = middle.y_mm;
    if (!turn_path_finite(candidate.lead_mm) || candidate.lead_mm <= 0.0f ||
        !turn_path_finite(candidate.cutoff_mm) || candidate.cutoff_mm <= 0.0f)
        return 0;

    *path = candidate;
    return 1;
}

/* Arc distance is measured from entry. Corner is (0, 0), entry is
 * (-lead_mm, 0), and exit is (0, direction*lead_mm). The incoming heading is
 * 0 and the outgoing heading is direction*pi/2. Distances outside the turn
 * sample its tangent straights. Pass a successfully built path. Returns 1
 * on success, or 0 with the output cleared on failure.
 */
static inline int turn_path_sample(const TurnPath *path, float distance_mm,
                                   TurnPathSample *sample)
{
    const TurnPathSample empty = {0};
    TurnPathSample point = {0};
    float sign;

    if (!sample)
        return 0;
    *sample = empty;
    if (!path || (path->direction != -1 && path->direction != 1) ||
        !turn_path_finite(distance_mm))
        return 0;

    if (distance_mm <= 0.0f)
    {
        point.x_mm = distance_mm - path->lead_mm;
    }
    else if (distance_mm >= path->length_mm)
    {
        point.y_mm = path->lead_mm + (distance_mm - path->length_mm);
        point.yaw_rad = TURN_PATH_HALF_PI_RAD;
    }
    else if (distance_mm <= 0.5f * path->length_mm)
    {
        point = turn_path_first_half(path, distance_mm);
        point.x_mm -= path->lead_mm;
    }
    else
    {
        const TurnPathSample mirrored = turn_path_first_half(path, path->length_mm - distance_mm);
        point.x_mm = -mirrored.y_mm;
        point.y_mm = path->lead_mm - mirrored.x_mm;
        point.yaw_rad = TURN_PATH_HALF_PI_RAD - mirrored.yaw_rad;
        point.curvature_per_mm = mirrored.curvature_per_mm;
    }

    if (!turn_path_finite(point.x_mm) || !turn_path_finite(point.y_mm))
        return 0;
    sign = (float)path->direction;
    point.y_mm *= sign;
    point.yaw_rad *= sign;
    point.curvature_per_mm *= sign;
    *sample = point;
    return 1;
}

static inline int turn_path_within_corridor(const TurnPath *path, float max_cutoff_mm)
{
    return path && path->direction != 0 &&
           turn_path_finite(max_cutoff_mm) && max_cutoff_mm > 0.0f &&
           path->cutoff_mm > 0.0f && path->cutoff_mm <= max_cutoff_mm;
}

#endif
