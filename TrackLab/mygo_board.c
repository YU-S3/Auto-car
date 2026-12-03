/* PC-only virtual board. One binary exchange per iteration of the actual MyGo app. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <time.h>
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
/* Windows' legacy address qualifiers collide with camera coordinate names. */
#undef near
#undef far
#include <fcntl.h>
#include <io.h>
#endif

/* Host wall time only. The model clock still advances solely through sensors[]. */
static int64_t vision_started;
static int32_t vision_ns = -1;
static int32_t virtual_far_only;
static int64_t perf_ns(void)
{
#ifdef _WIN32
    static LARGE_INTEGER frequency;
    LARGE_INTEGER ticks;
    if (!frequency.QuadPart) QueryPerformanceFrequency(&frequency);
    QueryPerformanceCounter(&ticks);
    return ticks.QuadPart / frequency.QuadPart * 1000000000LL +
           ticks.QuadPart % frequency.QuadPart * 1000000000LL / frequency.QuadPart;
#else
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000000000LL + t.tv_nsec;
#endif
}
static inline void virtual_vision_begin(void) { vision_started = perf_ns(); }
static inline void virtual_vision_end(void) { vision_ns = (int32_t)(perf_ns() - vision_started); }
static void virtual_scheduler_tick(void);
#include "app/vehicle_app.c"

static int32_t sensors[9]; /* ms, L/R cumulative counts, yaw, cV, S3, IMU, camera, number of fields */
#if __has_include("board/imu_profile.h")
#include "board/imu_profile.h"
#define VIRTUAL_IMU_SAMPLED 1
#elif defined(VIRTUAL_IMU_CONFIG)
#define VIRTUAL_IMU_SAMPLED 1
#if VIRTUAL_IMU_CONFIG == 0x40
enum { MYGO_IMU_HZ=104, MYGO_GYRO_LIMIT_CDPS=25000 };
static int mygo_gyro_cdps(int raw) { return raw * 875 / 1000; }
#elif VIRTUAL_IMU_CONFIG == 0x6c
enum { MYGO_IMU_HZ=416, MYGO_GYRO_LIMIT_CDPS=200000, MYGO_GYRO_MDPS_PER_LSB=70 };
static int mygo_gyro_cdps(int raw) { return raw * MYGO_GYRO_MDPS_PER_LSB / 10; }
#else
enum { MYGO_IMU_HZ=VIRTUAL_IMU_CONFIG == 0x68 ? 416 : 104, MYGO_GYRO_LIMIT_CDPS=100000, MYGO_GYRO_MDPS_PER_LSB=35 };
static int mygo_gyro_cdps(int raw) { return raw * 35 / 10; }
#endif
#endif
#ifdef VIRTUAL_IMU_SAMPLED
static int32_t imu_sample_slot = -1, imu_z_raw;
static bool imu_data_ready;
#endif
static int32_t outputs[3], goals[2], last_count[2];
static uint32_t serial, consumed, completed, deadline;
static bool started, expired;
static uint8_t camera_image[BOARD_FRAME_BYTES];
static uint8_t following_image[BOARD_FRAME_BYTES];
static bool camera_has_pair;
static int32_t pairs_consumed, pairs_with_changed_pixels;
_Static_assert(sizeof(int) == 4, "The host protocol needs 32-bit integers");

/* Forward the original wheel calculation and observe its final target. */
#if !VIRTUAL_NUMBERED_ONLY && !VIRTUAL_PHOTO_ONLY
int __real_speed_update(WheelLoop *, int, int, int, int, int, int, int *);
int __wrap_speed_update(WheelLoop *w, int goal, int delta, int cpr, int dt,
                        int trim, int breakaway, int *requested)
{
    int pwm = __real_speed_update(w, goal, delta, cpr, dt, trim, breakaway, requested);
    goals[w == &vehicle.wheel[1]] = *requested;
    return pwm;
}
#endif

static void publish(void)
{
    const RouteControl *r = &vehicle.route;
#if VIRTUAL_NUMBERED_ONLY
    const CourseFollower *course = &vehicle.course;
    static FILE *events;
    static int last_phase = -1, last_bend = -1, last_speed_stage = -1;
    static int32_t entry_difference;
    if (!events) {
        events = fopen("numbered-events.csv", "w");
        if (!events) exit(2);
        fputs("ms,phase,fault,corners,edge,speed_stage,x_m,y_m,travel_m,last_seen_ms,last_seen_travel_m,heading_mdeg,yaw_cdps\n", events);
    }
    if (r->phase != last_phase || r->corners != last_bend || course->exit_speed_stage != last_speed_stage) {
        fprintf(events, "%u,%d,%d,%d,%d,%d,%.5f,%.5f,%.5f,%u,%.5f,%d,%d\n",
                board_now_ms(),r->phase,r->fault,r->corners,course->edge,course->exit_speed_stage,
                course->x,course->y,course->travel,course->last_seen_ms,course->last_seen_travel,
                r->heading_mdeg,vehicle.yaw_cdps);
        if (r->phase != last_phase && r->phase < PARKED)
            entry_difference = vehicle.count[1] - vehicle.count[0];
        last_phase = r->phase; last_bend = r->corners; last_speed_stage = course->exit_speed_stage;
    }
#endif
#if VIRTUAL_PHOTO_ONLY
    static FILE *events;
    static int last_drive_phase = -1, last_reason = -1, last_photo_phase = -1;
    static uint32_t last_frame;
    static int32_t entry_difference;
    if (!events) {
        events = fopen("photo-events.csv", "w");
        if (!events) exit(2);
        fputs("ms,step,phase,fault,photo_phase,reason,frame,ports,row,corner_frames,strong,range_mm,range_error_mm,exit_frames,heading_mdeg,yaw_cdps,mean_mm_s,line_ms\n", events);
    }
    if (r->phase != last_drive_phase && r->phase < PARKED)
        entry_difference = vehicle.count[1] - vehicle.count[0];
    const RoutePhotoState *photo = &vehicle.plan.photo;
    if (vehicle.frame_sequence != last_frame || r->phase != last_drive_phase ||
        (int)photo->reason != last_reason || (int)photo->phase != last_photo_phase) {
#if __has_include("control/vehicle_model.h")
        const int range = photo->corner_frames ? vm_travel_mm(photo->corner_odo,vehicle_odo(&vehicle)) : -1;
#elif __has_include("control/common/vehicle_model.h")
#ifdef MYGO_ALLOW_REVERSE_WHEEL
        const int odo = vehicle_odo(&vehicle);
#else
        const int odo = vehicle_model_route_odo(vehicle.count[0], vehicle.count[1]);
#endif
        const int range = photo->corner_frames ? vehicle_model_odo_delta_mm(photo->corner_odo,odo) : -1;
#else
        const int odo = lap_odo(vehicle.count[0], vehicle.count[1]);
        const int range = photo->corner_frames ?
            (int)(((int64_t)photo->corner_odo - odo) * 72 / RIGHT_COUNTS_PER_REV) : -1;
#endif
        fprintf(events,"%u,%d,%d,%d,%d,%d,%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%u\n",
                board_now_ms(),vehicle.plan.step_idx,r->phase,r->fault,photo->phase,photo->reason,
                vehicle.frame_sequence,vehicle.photo_ports,vehicle.photo_junction_row,photo->corner_frames,
                photo->corner_strong,range,photo->corner_error_mm,photo->exit_confirmations,
                r->heading_mdeg,vehicle.yaw_cdps,vehicle.photo_mean,vehicle.photo_line_ms);
        last_frame = vehicle.frame_sequence;
        last_drive_phase = r->phase;
        last_reason = photo->reason;
        last_photo_phase = photo->phase;
    }
#elif VIRTUAL_PHOTO_STAGES
    static FILE *events;
    static int last_phase = -1, last_reason = -1, last_step = -1;
    if (!events) {
        events = fopen("photo-events.csv", "w");
        if (!events) exit(2);
        fputs("ms,step,photo_phase,reason,frame,confirmations,heading_mdeg,yaw_cdps,mean_mm_s\n", events);
    }
    if (vehicle.photo_phase != last_phase || vehicle.photo_reason != last_reason || r->corners != last_step) {
        fprintf(events,"%u,%d,%d,%d,%u,%d,%d,%d,%d\n",board_now_ms(),r->corners,vehicle.photo_phase,
                vehicle.photo_reason,vehicle.frame_sequence,vehicle.photo_exit_confirmations,
                r->heading_mdeg,vehicle.yaw_cdps,vehicle.photo_mean);
        last_phase=vehicle.photo_phase; last_reason=vehicle.photo_reason; last_step=r->corners;
    }
#endif
    int32_t snapshot[] = {
        r->phase, r->fault, r->corners, vehicle.view.valid, vehicle.view.near_x,
        vehicle.view.far_x, vehicle.view.support, outputs[0], outputs[1], outputs[2],
        r->heading_mdeg, goals[0], goals[1], r->yaw_goal, (int)expired,
        (int)vehicle.frame_sequence, r->misses,
#if VIRTUAL_NUMBERED_ONLY
        vehicle.count[1] - vehicle.count[0] - entry_difference,
        r->heading_mdeg - r->pivot_start_mdeg, r->age_ms, (int)course->exit_frames,
#elif VIRTUAL_PHOTO_ONLY
        vehicle.count[1] - vehicle.count[0] - entry_difference,
        r->heading_mdeg - r->pivot_start_mdeg, r->age_ms, vehicle.photo_exit_confirmations,
#else
        vehicle.count[1] - r->right0 - (vehicle.count[0] - r->left0),
        r->heading_mdeg - r->pivot_start_mdeg, r->age_ms, r->confirmations,
#endif
        vehicle.view.side_y, vehicle.view.diode_y, vehicle.view.elbow_y,
        pairs_consumed, pairs_with_changed_pixels,
#if MYGO_CAMERA_PAIR
        r->unseen_ms, r->guide_horizon_ms,
        lap_odo(vehicle.count[0], vehicle.count[1]) - r->guide_distance,
        r->heading_mdeg - r->guide_heading
#else
        0, 0, 0, 0
#endif
        , vision_ns, virtual_far_only
    };
    if (fwrite(snapshot, sizeof(snapshot), 1, stdout) != 1 || fflush(stdout)) exit(2);
}

static void virtual_scheduler_tick(void)
{
    if (started) publish();
    if (fread(sensors, sizeof(sensors), 1, stdin) != 1) exit(feof(stdin) ? 0 : 2);
    started = true;
#ifdef VIRTUAL_IMU_SAMPLED
    /* Latch independently of polling; a read consumes one pair of ready flags. */
    int32_t slot = (int32_t)((int64_t)sensors[0] * MYGO_IMU_HZ / 1000);
    if (!sensors[6]) imu_data_ready = false;
    if (slot != imu_sample_slot) {
        imu_sample_slot = slot;
        int yaw = sensors[3];
        if (yaw > MYGO_GYRO_LIMIT_CDPS) yaw = MYGO_GYRO_LIMIT_CDPS;
        if (yaw < -MYGO_GYRO_LIMIT_CDPS) yaw = -MYGO_GYRO_LIMIT_CDPS;
#if defined(VIRTUAL_IMU_CONFIG) && VIRTUAL_IMU_CONFIG == 0x40 && !__has_include("board/imu_profile.h")
        imu_z_raw = (-yaw * 1000 + (yaw > 0 ? -437 : 437)) / 875;
#else
        int half = MYGO_GYRO_MDPS_PER_LSB / 2;
        imu_z_raw = (-yaw * 10 + (yaw > 0 ? -half : half)) / MYGO_GYRO_MDPS_PER_LSB;
#endif
        imu_data_ready = sensors[6] != 0;
    }
#endif
    if (sensors[8] < 0 || sensors[8] > 2) exit(2);
    if (sensors[8]) {
        if (fread(camera_image, sizeof(camera_image), 1, stdin) != 1) exit(2);
        camera_has_pair = sensors[8] == 2;
        if (camera_has_pair && fread(following_image, sizeof(following_image), 1, stdin) != 1) exit(2);
        ++serial;
        completed = board_now_ms();
    }
    if (deadline && board_now_ms() >= deadline) board_drive_guard_isr();
}

bool board_io_init(void) { return true; }
bool board_drive_init(void) { board_drive_cut(); return true; }
bool board_camera_init(void) { return true; }
void board_display_init(void) {}
void board_display_status(const char *status, unsigned fault)
{
    (void)status; (void)fault;
    if (vehicle.route.phase >= PARKED) { publish(); exit(0); }
}
uint32_t board_now_ms(void) { return (uint32_t)sensors[0]; }
#ifdef VIRTUAL_DISPLAY_MONITOR
void board_display_monitor(const BoardDisplayTelemetry *telemetry, uint8_t page)
{
    (void)page;
    board_display_status(telemetry->status, telemetry->fault);
}
#endif
bool board_key_pressed(void) { return sensors[5] != 0; }
int board_battery_cv(void) { return sensors[4]; }
bool board_imu_sample(int accel[3], int gyro[3])
{
    if (!sensors[6]) return false;
    accel[0] = accel[1] = gyro[0] = gyro[1] = 0;
    accel[2] = -1000;
#ifdef VIRTUAL_IMU_SAMPLED
    if (!imu_data_ready) return false;
    imu_data_ready = false;
    gyro[2] = mygo_gyro_cdps(imu_z_raw);
#else
    gyro[2] = -sensors[3];
#endif
    return true;
}
void board_encoder_delta(int delta[2])
{
    for (int i = 0; i < 2; ++i) {
        delta[i] = (int16_t)(sensors[i + 1] - last_count[i]);
        last_count[i] = sensors[i + 1];
    }
}
bool board_camera_take(uint8_t pixels[BOARD_FRAME_BYTES],
#if MYGO_CAMERA_PAIR
                       uint8_t next[BOARD_FRAME_BYTES], bool *has_next,
#endif
                       uint32_t *seq, uint32_t *at)
{
#if MYGO_CAMERA_PAIR
    *has_next = false;
#endif
    if (!sensors[7] || consumed == serial) return false;
    consumed = serial;
    *seq = serial;
    *at = completed;
    memcpy(pixels, camera_image, sizeof(camera_image));
#if MYGO_CAMERA_PAIR
    if (camera_has_pair) {
        memcpy(next, following_image, sizeof(following_image));
        *has_next = true;
        ++pairs_consumed;
        if (memcmp(camera_image, following_image, sizeof(camera_image))) ++pairs_with_changed_pixels;
    }
#endif
    return true;
}
void board_wheels_off(void)
{
    outputs[0] = outputs[1] = 0;
    goals[0] = goals[1] = 0;
}
#if MYGO_CAMERA_CONTINUOUS
bool board_camera_take_fields(uint8_t pixels[BOARD_FRAME_BYTES], uint8_t next[BOARD_FRAME_BYTES],
                              bool *has_next, BoardCameraField fields[2])
{
    (void)next;
    *has_next = false;
    if (!sensors[7] || consumed == serial) return false;
    static int period, age;
    if (!period) {
        const char *p=getenv("VIRTUAL_FIELD_MS"), *a=getenv("VIRTUAL_FIELD_AGE");
        if (!p || !a || (period=atoi(p)) <= 0 || (age=atoi(a)) < (period+1)/2) exit(2);
    }
    uint32_t middle = completed > (unsigned)age ? completed-age : 0;
    uint32_t start = middle > (unsigned)(period/2) ? middle-period/2 : 0;
    uint32_t end = middle+(unsigned)(period-period/2);
    fields[0]=(BoardCameraField){serial, start, end < completed ? end : completed};
    memcpy(pixels,camera_image,sizeof(camera_image));
    consumed = serial;
    return true;
}
#endif
void board_drive_cut(void) { board_wheels_off(); outputs[2] = 0; deadline = 0; }
void board_drive_guard_isr(void) { expired = true; board_drive_cut(); }
bool board_drive_expired(void) { return expired; }
bool board_fan_signal_ok(void) { return !expired && outputs[2] > 0; }

#if __has_include("board/drive_output.h")
#include "board/drive_output.h"
static WheelDirection virtual_direction[2];
#endif
bool board_drive_apply(int left, int right, int fan)
{
#if __has_include("board/drive_output.h")
    const int min_pwm = -MYGO_PWM_LIMIT, max_pwm = MYGO_PWM_LIMIT;
#else
    const int min_pwm = 0, max_pwm = 1000;
#endif
    if (!(left || right || fan)) { board_drive_cut(); return !expired; }
    if (!MYGO_ENABLE_DRIVE || expired || left < min_pwm || left > max_pwm ||
        right < min_pwm || right > max_pwm || fan <= 0 || fan > 1000) {
        board_drive_cut();
        return false;
    }
#if __has_include("board/drive_output.h")
    left = wheel_commutate(&virtual_direction[0],left,board_now_ms());
    right = wheel_commutate(&virtual_direction[1],right,board_now_ms());
#endif
    outputs[0] = left; outputs[1] = right; outputs[2] = fan;
#if VIRTUAL_PHOTO_STAGES || VIRTUAL_NUMBERED_ONLY
    goals[0] = vehicle.target[0]; goals[1] = vehicle.target[1];
#endif
    deadline = board_now_ms() + VIRTUAL_GUARD_MS;
    return true;
}

int main(void)
{
#ifdef _WIN32
    _setmode(_fileno(stdin), _O_BINARY);
    _setmode(_fileno(stdout), _O_BINARY);
#endif
    vehicle_app_run();
    return 0;
}
