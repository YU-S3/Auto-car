/**
 * @file test_vehicle_app.c
 * @brief 主机调度与安全互锁单元测试：使用模拟板级输入验证 vehicle_app.c 单一照片路线控制行为。
 */
#include <assert.h>
#include <stdio.h>

#include "../app/vehicle_app.c"

/* ==================== 模拟板级驱动桩 ==================== */
static uint32_t fake_ms;
static bool fake_expired, fake_key, cut;
static uint32_t fake_frame, fake_completed;
static int fake_delta[2];
static int fake_accel[3] = {0, 0, 1000};
static int fake_gyro[3];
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
bool board_imu_sample(int accel_mg[3], int gyro_cdps[3])
{
    for (int i = 0; i < 3; ++i) {
        accel_mg[i] = fake_accel[i];
        gyro_cdps[i] = fake_gyro[i];
    }
    return true;
}

bool board_camera_init(void) { return true; }
bool board_camera_take(uint8_t pixels[BOARD_FRAME_BYTES], uint8_t next_pixels[BOARD_FRAME_BYTES],
                       bool *has_next, uint32_t *sequence, uint32_t *completed)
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
#if MYGO_CAMERA_CONTINUOUS || defined(MYGO_CAMERA_FIELD_METADATA)
bool board_camera_take_fields(uint8_t pixels[BOARD_FRAME_BYTES],
                              uint8_t next_pixels[BOARD_FRAME_BYTES],
                              bool *has_next,
                              BoardCameraField fields[2])
{
    uint32_t sequence = 0, completed = 0;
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

static void tick(Vehicle *v)
{
    fake_ms += WHEEL_PERIOD_MS;
    if (v->route.phase == STRAIGHT && !v->plan.steps)
        route_plan_init(&v->plan, MYGO_NUMBERED_PHOTO_PLAN, MYGO_NUMBERED_PHOTO_STEP_COUNT, 0, v->route.heading_mdeg);
    if (v->view.valid && v->last_decision == fake_ms - WHEEL_PERIOD_MS) {
        v->photo_line_ms = v->photo_view_ms = v->last_decision;
        v->photo_view = v->view;
        v->fresh_view_ms = v->last_decision;
    }
    control_tick(v, fake_ms);
}

/* On-car first bend, frames 405 and 409. Drive the planner and the line
 * watchdog together, without tick() supplying synthetic line timestamps. */
static void test_exit_into_visible_junction(void)
{
    Vehicle v = {0};
    int goals[2] = {0};
    route_plan_init(&v.plan, MYGO_NUMBERED_PHOTO_PLAN, MYGO_NUMBERED_PHOTO_STEP_COUNT, 0, 0);
    v.route.phase = STRAIGHT;
    v.photo_phase = v.plan.photo.phase = PHOTO_RECOVERY;
    v.plan.photo.phase_start_ms = 6500;
    v.plan.photo.phase_start_odo = 114885;
    v.plan.photo.exit_heading_mdeg = 90000;
    v.photo_start_ms = 3854;
    v.photo_line_ms = 6063;
    v.route.heading_mdeg = 84338;
    v.photo_view = (RouteView){1, 67, 57, -1, -1, 33, 164, 61};
    RoutePhotoObservation frame = {
        .frame_seq = 405, .captured_ms = 6516, .uncertainty_ms = 7,
        .capture_odo = 114885, .capture_heading_mdeg = 85161,
        .junction = {.detected = 1, .cx = 54, .cy = 32, .ports = 7, .confidence = 80},
        .junction_range_mm = 268, .junction_error_mm = 25, .junction_strong = 1
    };
    v.powered_odo_correction = 115000;
    v.imu_ms = v.fresh_view_ms = 6530;
    v.photo_view_ms = frame.captured_ms;
    route_plan_submit_photo(&v.plan, &frame);
    photo_control(&v, 6530, 2, goals);
    assert(v.plan.photo.preview_count == 1 && v.plan.step_idx == 0 && v.photo_line_ms == 6063);

    frame.frame_seq = 409;
    frame.captured_ms = 6577;
    frame.capture_odo = 117557;
    frame.capture_heading_mdeg = 85270;
    frame.junction.cx = 53;
    frame.junction.cy = 40;
    frame.junction_range_mm = 228;
    frame.exit_far = 1;
    frame.exit_heading_mdeg = 84555;
    v.powered_odo_correction = 118183;
    v.imu_ms = v.fresh_view_ms = 6585;
    v.photo_view_ms = frame.captured_ms;
    route_plan_submit_photo(&v.plan, &frame);
    photo_control(&v, 6592, 2, goals);
    assert(v.route.corners == 1 && v.plan.step_idx == 1 && v.photo_phase == PHOTO_APPROACH);
    assert(v.photo_exit_confirmations == 1 && v.photo_reason == PHOTO_REASON_CANDIDATE);
    photo_control(&v, 6594, 2, goals);
    assert(v.route.phase != FAULT && v.photo_line_ms == 6577);

    /* A live camera supplying no further line must still stop the car. */
    v.photo_view.valid = 0;
    v.fresh_view_ms = v.imu_ms = 7018;
    photo_control(&v, 7018, 2, goals);
    assert(v.route.phase == FAULT && v.route.fault == NO_LINE);
}

int main(void)
{
    test_exit_into_visible_junction();
    cut = false;
    /* 1. 验证控制节拍计数、静置零偏标定、风机先起及看门狗超时切断 */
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

    /* 2. 验证照片路线在连续高速采样无段距先验下的视距制动上限，以及候选入弯→枢轴→出弯恢复超时切断 */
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
    route_plan_init(&planned.plan, MYGO_NUMBERED_PHOTO_PLAN, MYGO_NUMBERED_PHOTO_STEP_COUNT, 0, 0);
    planned.photo_gap_ms = 20;
    planned.photo_uncertainty_ms = 15;
    tick(&planned);
    assert(planned.route.phase == STRAIGHT && planned.route.fault == 0);
    assert(output[0] > 0 && output[1] > 0 && planned.target[0] > 0 && planned.target[1] > 0);
    /* 无段距先验时必须受 376 mm 相机视距物理制动上限约束，防止冲过第二弯制动窗 */
    float room = .001f*(376-PHOTO_RANGE_ERROR_MM) - car_model.radius;
    int sight = (int)(1000.f*vm_brake_envelope(room,0.f,vm_turn_speed(),.035f));
    assert(planned.photo_mean > 0 && planned.photo_mean <= sight);

    planned.photo_gap_ms = 40;
    planned.photo_uncertainty_ms = 0;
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

    planned.count[0] = mygo_mm_to_counts(67) * LEFT_COUNTS_PER_REV / RIGHT_COUNTS_PER_REV;
    planned.count[1] = mygo_mm_to_counts(67);
    tick(&planned);
    candidate.cam_sequence = 11;
    candidate.observed_ms = fake_ms;
    candidate.junction.cy = 80;
    photo_accept_vision(&planned, &candidate, fake_ms);
    tick(&planned);
    /* At row 80 the new mount still sees the corner 193 mm ahead of the axle. */
    assert(planned.route.phase == APPROACH && planned.photo_corner_sequence == 11);
    for(int mm=72; mm<=152 && planned.route.phase==APPROACH; mm+=5) {
        planned.count[0]=mygo_mm_to_counts(mm)*LEFT_COUNTS_PER_REV/RIGHT_COUNTS_PER_REV;
        planned.count[1]=mygo_mm_to_counts(mm);
        tick(&planned);
    }
    assert(planned.route.phase == PIVOT && planned.photo_corner_sequence == 11);
    assert(planned.route.turn_dir == 1 && planned.target[1] > planned.target[0]);

    /* 转角到达目标航向后自动进入出弯恢复阶段；若超时未见有效出弯线必须独立切断全部输出 */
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
    fake_delta[0] = fake_delta[1] = 0;

    /* 3. 验证短暂颠簸不误触发，持续倾仰/翘头 >= TILT_HOLD_MS 触发 TILT_LIMIT 停驱 */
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
    /* 连续采图模式下即使两场仅间隔 10 ms（低于旧 12/55 ms 门限）也均应立即发布 */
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

    /* 5. 驱动真实视觉邮箱消费路径，校验 S3 待机消抖、短按屏蔽与有效释放发车 */
    Vehicle start = {.imu_seen = true, .bias_samples = 32};
    VisionPacket ready = {.captured = true, .view = clean_view};
    for (int i = 0; i < 16; ++i) {
        fake_ms += 40u;
        start.imu_ms = fake_ms;
        ready.cam_sequence++;
        ready.completed_ms = ready.observed_ms = ready.support_ms = fake_ms;
        /* 上电初期先模拟按住 S3，再插入 1 次 <40 ms 短按干扰，最后执行有效按压并释放发车 */
        fake_key = i < 3 || i == 11 || i == 13 || i == 14;
        vision_mailbox_publish(&vision_mbox, &ready);
        consume_vision_mailbox(&start, fake_ms);
        assert(start.route.phase == (i == 15 ? STRAIGHT : WAIT));
    }
    assert(!fake_key);

    /* 6. 验证双核无锁 Ping-Pong VisionMailbox / ControlHintMailbox 原子收发 */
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
    ControlHint h_in = {STRAIGHT, 2, 100, 180000, 90000, 50000, 200, 48000, 180000, 0, 1, fake_ms, 99u, true, 0, 0, 0, 0, 0u, 1};
    ControlHint h_out = {0};
    control_hint_publish(&hbox, &h_in);
    assert(control_hint_read(&hbox, &h_out));
    assert(h_out.corners == 2 && h_out.exit_lock_ms == 200 && h_out.camera_ready && h_out.photo_step == 1);

    puts("PASS: 2/5 ms scheduler, dual-core Ping-Pong mailbox, stationary calibration, S3 start, fan lead, expiry cut, photo route control, NO_LINE & TILT_LIMIT protection, stale and duplicate frames");
    return 0;
}
