/**
 * @file test_vehicle_app.c
 * @brief 主机调度与安全互锁单元测试：使用模拟板级输入验证 vehicle_app.c 行为。
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "../app/vehicle_app.c"

/* ==================== 模拟板级驱动桩 ==================== */
static uint32_t fake_ms;
static bool fake_expired, fake_key, cut;
static uint32_t fake_frame, fake_completed;
static int fake_delta[2];
static int fake_accel[3] = {0, 0, 1000};
static int output[3];

bool board_io_init(void) { return true; }
uint32_t board_now_ms(void) { return fake_ms; }
bool board_key_pressed(void) { return fake_key; }
int board_battery_cv(void) { return 810; }
void board_encoder_delta(int delta[2])
{
    delta[0] = fake_delta[0];
    delta[1] = fake_delta[1];
}
bool board_imu_sample(int accel[3], int gyro[3])
{
    accel[0] = fake_accel[0];
    accel[1] = fake_accel[1];
    accel[2] = fake_accel[2];
    gyro[0] = gyro[1] = gyro[2] = 0;
    return true;
}
bool board_camera_init(void) { return true; }
bool board_camera_take(uint8_t pixels[BOARD_FRAME_BYTES],
                       uint8_t next_pixels[BOARD_FRAME_BYTES], bool *has_next,
                       uint32_t *sequence, uint32_t *completed)
{
    if (has_next) *has_next = false;
    (void)next_pixels;
    if (!fake_frame) return false;
    for (int y = 0; y < BOARD_FRAME_HEIGHT; ++y) {
        for (int x = 0; x < BOARD_FRAME_WIDTH; ++x)
            pixels[y * BOARD_FRAME_WIDTH + x] = (x >= 42 && x <= 48) ? 220 : 40;
    }
    *sequence = fake_frame;
    *completed = fake_completed;
    return true;
}
#if defined(MYGO_CAMERA_FIELD_METADATA) || MYGO_CAMERA_CONTINUOUS
bool board_camera_take_fields(uint8_t pixels[BOARD_FRAME_BYTES],
                              uint8_t next_pixels[BOARD_FRAME_BYTES], bool *has_next,
                              BoardCameraField fields[2])
{
    uint32_t sequence, completed;
    if (!board_camera_take(pixels, next_pixels, has_next, &sequence, &completed)) return false;
    fields[0] = (BoardCameraField){sequence, completed - 10u, completed};
    return true;
}
#endif
bool board_drive_init(void) { return true; }
void board_drive_cut(void) { cut = true; output[0] = output[1] = output[2] = 0; }
void board_wheels_off(void) { output[0] = output[1] = 0; }
bool board_drive_apply(int left, int right, int fan)
{
    output[0] = left;
    output[1] = right;
    output[2] = fan;
    return !cut;
}
bool board_fan_signal_ok(void) { return true; }
bool board_drive_expired(void) { return fake_expired; }

static uint8_t fake_flash[1024];
static uint32_t fake_flash_bytes;
bool board_flash_load_route(void *buf, uint32_t max_bytes, uint32_t *out_bytes)
{
    if (!fake_flash_bytes || fake_flash_bytes > max_bytes || !buf) return false;
    memcpy(buf, fake_flash, fake_flash_bytes);
    if (out_bytes) *out_bytes = fake_flash_bytes;
    return true;
}
bool board_flash_save_route(const void *buf, uint32_t bytes)
{
    if (!buf || !bytes || bytes > sizeof(fake_flash)) return false;
    memcpy(fake_flash, buf, bytes);
    fake_flash_bytes = bytes;
    return true;
}

static void tick(Vehicle *v)
{
    fake_ms += WHEEL_PERIOD_MS;
#if MYGO_ROUTE_PLAN_MODE
    if (v->route.phase == STRAIGHT && !v->plan.steps)
        route_plan_init(&v->plan, MYGO_NUMBERED_PHOTO_PLAN, 23, 0, v->route.heading_mdeg);
    if (v->view.valid && v->last_decision == fake_ms - WHEEL_PERIOD_MS) {
        v->photo_line_ms = v->photo_view_ms = v->last_decision;
        v->photo_view = v->view;
        v->fresh_view_ms = v->last_decision;
    }
#elif MYGO_UNIFIED_ROUTE
    if (v->route.phase == STRAIGHT && !v->unified_ctrl.initialized)
        unified_load_or_init_route(v, lap_odo(v->count[0], v->count[1]), v->route.heading_mdeg, fake_ms - WHEEL_PERIOD_MS);
    if (v->view.valid && v->last_decision == fake_ms - WHEEL_PERIOD_MS) {
        v->unified_view_ms = v->last_decision;
        v->unified_view = v->view;
        v->fresh_view_ms = v->last_decision;
    }
#endif
    control_tick(v, fake_ms);
}

int main(void)
{
    /* 1. 验证 5 ms 周期计数、静置零偏标定与 450 ms 风机先起后再允许轮组出力 */
    Vehicle test = {0};
    test.next_tick = WHEEL_PERIOD_MS;
    for (int n = 0; n < 32; ++n) tick(&test);
    assert(imu_ready(&test, fake_ms));
    assert(test.max_tick_gap_ms == WHEEL_PERIOD_MS && test.missed_slots == 0);
    assert(output[0] == 0 && output[1] == 0 && output[2] == 0);

    RouteView clean_view = {1, STRAIGHT_CENTRE_X, STRAIGHT_CENTRE_X, -1, -1, -1, 160, 60};
    test.route.phase = STRAIGHT;
    test.view = clean_view;
    for (int n = 0; n < FAN_LEAD_MS / WHEEL_PERIOD_MS; ++n) {
        test.last_decision = fake_ms;
        tick(&test);
        assert(output[0] == 0 && output[1] == 0);
    }
    assert(output[2] == FAN_RUN_PERMILLE);
    test.last_decision = fake_ms;
    test.fresh_view_ms = fake_ms;
    tick(&test);
    assert(output[0] > 0 && output[1] > 0);
    fake_expired = true;
    test.last_decision = fake_ms;
    tick(&test);
    assert(cut && output[0] == 0 && output[1] == 0 && output[2] == 0);
    assert(test.route.phase == FAULT && test.route.fault == DRIVE_EXPIRED);

    /* 2. 验证目标转速斜率限制（低速 +6 rev/s^2 -> 29 mrps；高速 +35 rev/s^2 -> 174 mrps） */
    int shaped[2] = {8000, 8000}, last_target[2] = {0, 0}, settle = 0;
    shape_wheel_targets(shaped, last_target, 5, 1, clean_view, 0, &settle);
#if MYGO_HIGH_SPEED_MODE
    assert(settle == 0 && shaped[0] == 174 && shaped[1] == 174);
#else
    assert(settle == 0 && shaped[0] == 29 && shaped[1] == 29);
#endif

    /* 3. 验证规划路线执行（course_control + course_allocate + 丢线超时保护 + 视觉纵向重定位） */
    cut = false;
    fake_expired = false;
    Vehicle planned = {0};
    planned.camera_ready = planned.imu_seen = true;
    planned.bias_samples = 32;
    planned.imu_ms = fake_ms;
    planned.last_tick = fake_ms;
    planned.next_tick = fake_ms + WHEEL_PERIOD_MS;
    planned.fan_ramp_ms = FAN_LEAD_MS;
    planned.fan_duty = FAN_RUN_PERMILLE;
    planned.view = clean_view;
    planned.route.phase = STRAIGHT;
    planned.last_decision = fake_ms;
    planned.fresh_view_ms = fake_ms;
    tick(&planned);
    assert(planned.route.phase == STRAIGHT && planned.route.fault == 0);
    assert(output[0] > 0 && output[1] > 0 && planned.target[0] > 0 && planned.target[1] > 0);

#if !MYGO_ROUTE_PLAN_MODE && !MYGO_UNIFIED_ROUTE
    /* 3a. 阶段 3.1：直道末段识别拐角时触发每弯一次的有界纵向重定位（<= 30 mm） */
    Vehicle reloc = planned;
    reloc.course.edge = 100;
    reloc.course.x = 0.216f;
    reloc.course.y = 0.0f;
    reloc.frame_sequence = 10u;
    reloc.view.elbow_y = 60;
    reloc.last_decision = fake_ms;
    reloc.fresh_view_ms = fake_ms;
    tick(&reloc);
    assert(reloc.course.reloc_count == 1u);
    assert(reloc.course.last_reloc_mm >= 25 && reloc.course.last_reloc_mm <= 30);
    reloc.frame_sequence = 11u;
    reloc.last_decision = fake_ms;
    reloc.fresh_view_ms = fake_ms;
    tick(&reloc);
    assert(reloc.course.reloc_count == 1u);

    /* 3b. 阶段 4.1：验证长直道允许 DRS 降阻，临近弯道自动退出 DRS */
#if MYGO_ENABLE_DRS
    Vehicle drs = planned;
    drs.course.edge = 25;
    drs.course.x = 1.371f;
    drs.course.y = 0.0f;
    drs.frame_sequence = 20u;
    drs.last_decision = fake_ms;
    drs.fresh_view_ms = fake_ms;
    tick(&drs);
    assert(course_drs_eligible(&drs.course, &drs.route) == 1);
    drs.course.edge = 105;
    drs.course.x = 0.300f;
    drs.frame_sequence = 21u;
    drs.last_decision = fake_ms;
    drs.fresh_view_ms = fake_ms;
    tick(&drs);
    assert(course_drs_eligible(&drs.course, &drs.route) == 0);
#endif

    fake_ms += 450;
    planned.imu_ms = fake_ms;
    planned.fresh_view_ms = fake_ms;
    tick(&planned);
    assert(planned.route.phase == FAULT && planned.route.fault == NO_LINE);
    assert(cut && output[0] == 0 && output[1] == 0);
#elif MYGO_ROUTE_PLAN_MODE
    /* First observation brakes. An independent, spatially matching frame
       authorizes a left turn when the wheel-control tick reaches the window. */
    route_plan_init(&planned.plan, MYGO_NUMBERED_PHOTO_PLAN, 23, 0, 0);
    planned.photo_gap_ms = 40;
    pose_history_reset(&planned.photo_poses);
    photo_record_pose(&planned, fake_ms);
    VisionPacket candidate = {
        .captured = true, .cam_sequence = 10, .photo_step = 0, .observed_ms = fake_ms,
        .junction = {.detected = 1, .cx = 45, .cy = 60, .ports = PORT_DOWN | PORT_LEFT,
                     .arm_left = 21, .confidence = 75},
    };
    photo_accept_vision(&planned, &candidate, fake_ms);
    tick(&planned);
    assert(planned.route.phase == APPROACH && planned.plan.photo.corner_frames == 1);
    assert(planned.photo_corner_sequence == 10);

    planned.count[0] = mygo_mm_to_counts(49) * LEFT_COUNTS_PER_REV / RIGHT_COUNTS_PER_REV;
    planned.count[1] = mygo_mm_to_counts(49);
    tick(&planned);
    candidate.cam_sequence = 11;
    candidate.observed_ms = fake_ms;
    candidate.junction.cy = 80;
    photo_accept_vision(&planned, &candidate, fake_ms);
    tick(&planned);
    assert(planned.route.phase == PIVOT && planned.photo_corner_sequence == 11);
    assert(planned.route.turn_dir == 1 && planned.target[1] > planned.target[0]);

    /* A new decision is not required to settle the turn. Without an exit
       observation the independent recovery budget must cut all outputs. */
    planned.route.heading_mdeg = 90000;
    planned.fresh_view_ms = fake_ms;
    tick(&planned);
    assert(planned.photo_phase == PHOTO_RECOVERY && planned.plan.step_idx == 0);
    planned.view.valid = 0;
    fake_ms += 710;
    planned.imu_ms = planned.fresh_view_ms = fake_ms;
    tick(&planned);
    assert(planned.route.phase == FAULT && planned.route.fault == NO_LINE);
    assert(cut && output[0] == 0 && output[1] == 0 && output[2] == 0);
#else
    /* Unified cold-start explore mode: learn corner distance, pivot, exit timeout cut,
     * and Flash persistence check. */
    fake_flash_bytes = 0u;
    planned.unified_gap_ms = 20u;
    planned.count[0] = mygo_mm_to_counts(600) * LEFT_COUNTS_PER_REV / RIGHT_COUNTS_PER_REV;
    planned.count[1] = mygo_mm_to_counts(600);
    pose_history_reset(&planned.unified_poses);
    pose_history_record(&planned.unified_poses, fake_ms, lap_odo(planned.count[0], planned.count[1]),
                        planned.route.heading_mdeg, unified_counts_to_mm);
    VisionPacket candidate = {
        .captured = true, .cam_sequence = 10, .photo_step = 0, .observed_ms = fake_ms,
        .junction = {.detected = 1, .cx = 45, .cy = 60, .ports = PORT_DOWN | PORT_LEFT,
                     .arm_left = 21, .confidence = 75},
    };
    unified_accept_vision(&planned, &candidate, fake_ms);
    tick(&planned);
    assert(planned.unified_out.phase == UNIFIED_APPROACH && planned.unified_ctrl.cand_frames == 1);

    planned.count[0] = mygo_mm_to_counts(649) * LEFT_COUNTS_PER_REV / RIGHT_COUNTS_PER_REV;
    planned.count[1] = mygo_mm_to_counts(649);
    tick(&planned);
    candidate.cam_sequence = 11;
    candidate.observed_ms = fake_ms;
    candidate.junction.cy = 80;
    unified_accept_vision(&planned, &candidate, fake_ms);
    tick(&planned);
    assert(planned.unified_out.phase == UNIFIED_PIVOT &&
           planned.unified_route.segments[0].dist_source == SEG_DIST_LEARNED &&
           planned.unified_route.segments[0].length_mm >= 720);
    assert(planned.route.turn_dir == 1 && planned.target[1] > planned.target[0]);

    planned.route.heading_mdeg = 90000;
    planned.fresh_view_ms = fake_ms;
    tick(&planned);
    assert(planned.unified_out.phase == UNIFIED_EXIT);
    planned.view.valid = 0;
    fake_ms += 710;
    planned.imu_ms = planned.fresh_view_ms = fake_ms;
    tick(&planned);
    assert(planned.route.phase == FAULT && planned.route.fault == NO_LINE);
    assert(cut && output[0] == 0 && output[1] == 0 && output[2] == 0);
#endif
    fake_delta[0] = fake_delta[1] = 0;

    /* 3b. 验证短暂颠簸不误触发，持续倾仰/翘头 >= TILT_HOLD_MS 触发 TILT_LIMIT 停驱 */
    cut = false;
    Vehicle tilted = {0};
    tilted.next_tick = fake_ms + WHEEL_PERIOD_MS;
    tilted.last_tick = fake_ms;
    for (int n = 0; n < 32; ++n) tick(&tilted);
    assert(imu_ready(&tilted, fake_ms) && tilted.gravity_mg[2] == 1000);
    tilted.camera_ready = true;
    tilted.route.phase = STRAIGHT;
    tilted.fan_ramp_ms = FAN_LEAD_MS;
    tilted.fan_duty = FAN_RUN_PERMILLE;
    tilted.view = clean_view;
    tilted.last_decision = fake_ms;
    tilted.fresh_view_ms = fake_ms;
    tick(&tilted);
    assert(tilted.route.phase == STRAIGHT && tilted.tilt_ms == 0);

    fake_accel[0] = 800; fake_accel[2] = 400;
    tilted.last_decision = fake_ms;
    tilted.fresh_view_ms = fake_ms;
    tick(&tilted);
    assert(tilted.route.phase == STRAIGHT && tilted.tilt_ms == WHEEL_PERIOD_MS);
    fake_accel[0] = 0; fake_accel[2] = 1000;
    tilted.last_decision = fake_ms;
    tilted.fresh_view_ms = fake_ms;
    tick(&tilted);
    assert(tilted.route.phase == STRAIGHT && tilted.tilt_ms == 0);

    fake_accel[0] = 800; fake_accel[2] = 400;
    for (int n = 0; n < TILT_HOLD_MS / WHEEL_PERIOD_MS + 1; ++n) {
        tilted.last_decision = fake_ms;
        tilted.fresh_view_ms = fake_ms;
        tick(&tilted);
        if (tilted.route.phase == FAULT) break;
    }
    assert(tilted.route.phase == FAULT && tilted.route.fault == TILT_LIMIT);
    assert(cut && output[0] == 0 && output[1] == 0 && output[2] == 0);
    fake_accel[0] = 0; fake_accel[2] = 1000;

    /* 4. 验证重复帧与过期帧拒收逻辑 */
    Vehicle waiting = {0};
    waiting.camera_ready = waiting.imu_seen = true;
    waiting.bias_samples = 32;
    waiting.imu_ms = fake_ms;
    waiting.last_decision = fake_ms - VISION_INTERVAL_MS;
    fake_completed = fake_ms;
    fake_frame = 1;
    vision_tick(&waiting, fake_ms);
    assert(waiting.route.fresh == 1);
    assert(waiting.frame_sequence == 1 && waiting.fresh_view_ms == fake_completed);
    fake_ms += VISION_INTERVAL_MS;
    vision_tick(&waiting, fake_ms);
    assert(waiting.route.fresh == 1 && waiting.frame_sequence == 1);
    fake_ms += CAMERA_WAIT_MS;
    fake_frame = 2;
    vision_tick(&waiting, fake_ms);
    assert(waiting.route.fresh == 0 && waiting.frame_sequence == 1);
#if MYGO_CAMERA_CONTINUOUS
    /* Two fields 10 ms apart both publish, despite the legacy 12/55 ms gate. */
    fake_ms += 10u;
    fake_frame = 3;
    fake_completed = fake_ms;
    vision_tick(&waiting, fake_ms);
    assert(waiting.frame_sequence == 3);
    const bool first_buffer = vision_worker.previous_in_next;
    fake_ms += 10u;
    fake_frame = 4;
    fake_completed = fake_ms;
    vision_tick(&waiting, fake_ms);
    assert(waiting.frame_sequence == 4 && vision_worker.previous_in_next != first_buffer);
#endif

    /* 5. 验证双核无锁 Ping-Pong VisionMailbox / ControlHintMailbox 原子收发 */
    VisionMailbox mbox = {0};
    uint32_t reader_seq = 0;
    VisionPacket rx = {0};
    assert(!vision_mailbox_try_take(&mbox, &reader_seq, &rx));
    VisionPacket tx1 = {0};
    tx1.captured = true;
    tx1.cam_sequence = 11u;
    tx1.view.valid = 1;
    tx1.view.near_x = 45;
    vision_mailbox_publish(&mbox, &tx1);
    assert(mbox.active_idx == 1u);
    assert(vision_mailbox_try_take(&mbox, &reader_seq, &rx));
    assert(rx.captured && rx.cam_sequence == 11u && rx.view.near_x == 45);
    assert(!vision_mailbox_try_take(&mbox, &reader_seq, &rx));

    VisionPacket tx2 = {0};
    tx2.captured = true;
    tx2.cam_sequence = 12u;
    tx2.view.valid = COMPONENT_STEM;
    tx2.view.near_x = 46;
    vision_mailbox_publish(&mbox, &tx2);
    assert(mbox.active_idx == 0u);
    assert(vision_mailbox_try_take(&mbox, &reader_seq, &rx));
    assert(rx.cam_sequence == 12u && rx.view.valid == COMPONENT_STEM);

    ControlHintMailbox hbox = {0};
    ControlHint h_in = {STRAIGHT, 2, 100, 180000, 90000, 50000, 0, 200, 48000, 180000, 0, 1, fake_ms, 99u, true, 0, 0, 0, 0, 0u, -1};
    ControlHint h_out = {0};
    control_hint_publish(&hbox, &h_in);
    assert(control_hint_read(&hbox, &h_out));
    assert(h_out.corners == 2 && h_out.exit_lock_ms == 200 && h_out.camera_ready);

    puts("PASS: 2/5 ms scheduler, dual-core Ping-Pong mailbox, stationary calibration, fan lead, expiry cut, target shaping, planned route control, NO_LINE & TILT_LIMIT protection, stale and duplicate frames");
    return 0;
}
