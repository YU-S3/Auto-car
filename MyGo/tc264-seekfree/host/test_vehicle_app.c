/**
 * @file test_vehicle_app.c
 * @brief 主机调度与安全互锁单元测试：使用模拟板级输入验证 vehicle_app.c 单一照片路线控制行为。
 */
#include <assert.h>
#include <stdio.h>

#include "../app/vehicle_app.c"
#include "../board/drive_output.h"
#include "../control/planning/turn_path.h"

/* ==================== 模拟板级驱动桩 ==================== */
static uint32_t fake_ms;
static bool fake_expired, fake_key, cut;
static bool fake_imu_ok = true;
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
    if (!fake_imu_ok) return false;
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

int main(void)
{
    ChassisTracker braking = {.shaped_mean_mps = 2.f};
    ChassisTrackInput braking_in = {.target_mean_mps = .6f, .wheel_max_mps = 4.f,
        .yaw_meas_rad_s = 20.f, .brake_mps2 = 2.5f, .accel_mps2 = 4.f,
        .dt_s = .01f, .fan_duty = .35f};
    for (int i = 0; i < 10; ++i) chassis_tracking_step(&braking, &braking_in);
    assert(braking.shaped_mean_mps < 1.88f);
    assert(vm_line_yaw_at(3.f, .3f, 0.f, .1f, .75f) >
           vm_line_yaw_at(3.f, .3f, 0.f, .1f, .35f));
    assert(vm_line_yaw(3.f, .3f, 0.f, .1f) ==
           vm_line_yaw_at(3.f, .3f, 0.f, .1f, .001f * MYGO_FAN_PERMILLE));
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
    for (int n = 0; n < 40 / WHEEL_PERIOD_MS && (!output[0] || !output[1]); ++n) {
        test.last_decision = fake_ms;
        tick(&test);
    }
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
    assert(planned.target[0] > 0 && planned.target[1] > 0);
    /* 无段距先验时按当前相机标定和转弯半径保留物理制动空间。 */
    const float sight_room = .001f * (vision_ground_range_mm(PHOTO_PREVIEW_ROW) - PHOTO_RANGE_ERROR_MM) -
                             car_model.radius;
    const int sight_cap = (int)(1000.f * vm_brake_envelope(sight_room, 0.f, vm_turn_speed(), 0.f));
    assert(planned.photo_mean > PHOTO_FALLBACK_MM_S && planned.photo_mean <= sight_cap);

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
    assert(planned.plan.photo.corner_frame_seq == 10);

    planned.count[0] = mygo_mm_to_counts(49) * LEFT_COUNTS_PER_REV / RIGHT_COUNTS_PER_REV;
    planned.count[1] = mygo_mm_to_counts(49);
    tick(&planned);
    candidate.cam_sequence = 11;
    candidate.observed_ms = fake_ms;
    candidate.junction.cy = 80;
    photo_accept_vision(&planned, &candidate, fake_ms);
    tick(&planned);
    assert(planned.route.phase == PIVOT && planned.plan.photo.corner_frame_seq == 11);
    assert(planned.route.turn_dir == 1 && planned.target[1] > planned.target[0]);

    /* The corner can originate from the previous step's paired preview. The
     * application needs no second copy of the observation to project the exit. */
    Vehicle preview_anchor = {0};
    preview_anchor.plan.photo.corner_frames = 2;
    preview_anchor.plan.photo.corner_frame_seq = 11;
    preview_anchor.plan.photo.corner_x_mm = 100.f;
    preview_anchor.plan.photo.corner_y_mm = 200.f;
    preview_anchor.photo_poses.x_mm = 150.f;
    preview_anchor.photo_poses.y_mm = 180.f;
    float along_mm = 0.f, across_mm = 0.f;
    assert(photo_corner_vector(&preview_anchor, &along_mm, &across_mm));
    assert(fabsf(along_mm - 50.f) < 1e-4f && fabsf(across_mm - 20.f) < 1e-4f);
    preview_anchor.plan.photo.corner_frames = 0;
    assert(!photo_corner_vector(&preview_anchor, &along_mm, &across_mm));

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
    ControlHint h_in = {STRAIGHT, 2, 100, 180000, 90000, 50000, 200, 48000, 180000, 0, 1, fake_ms, 99u, true, 0, 0, 0, 0, 0u, 1, PHOTO_RECOVERY};
    ControlHint h_out = {0};
    control_hint_publish(&hbox, &h_in);
    assert(control_hint_read(&hbox, &h_out));
    assert(h_out.corners == 2 && h_out.exit_lock_ms == 200 && h_out.camera_ready && h_out.photo_step == 1 &&
           h_out.photo_phase == PHOTO_RECOVERY);

    /* 7. 验证 T1/S4: 直道 IMU 过期超过 35 ms 立即切出闭环停驱并冻结控制日志 */
    cut = false;
    fake_imu_ok = false;
    control_trace_count = 0u;
    control_trace_frozen = false;
    Vehicle stale_imu = {0};
    stale_imu.camera_ready = stale_imu.imu_seen = true;
    stale_imu.bias_samples = 32;
    stale_imu.imu_ms = fake_ms;
    stale_imu.last_tick = fake_ms;
    stale_imu.next_tick = fake_ms + WHEEL_PERIOD_MS;
    stale_imu.fan_ramp_ms = FAN_LEAD_MS;
    stale_imu.fan_duty = FAN_RUN_PERMILLE;
    stale_imu.yaw_cdps = 1500;
    stale_imu.view = clean_view;
    stale_imu.route.phase = STRAIGHT;
    stale_imu.last_decision = fake_ms;
    stale_imu.fresh_view_ms = fake_ms;
    route_plan_init(&stale_imu.plan, MYGO_NUMBERED_PHOTO_PLAN, MYGO_NUMBERED_PHOTO_STEP_COUNT, 0, 0);
    fake_ms += 40u;
    stale_imu.last_decision = fake_ms - WHEEL_PERIOD_MS;
    stale_imu.fresh_view_ms = fake_ms;
    tick(&stale_imu);
    assert(stale_imu.route.phase == FAULT && stale_imu.route.fault == IMU_LOST);
    assert(cut && output[0] == 0 && output[1] == 0 && output[2] == 0);
    assert(control_trace_frozen && control_trace_count == 1u && control_trace[0].fault == IMU_LOST);

    /* 150 ms 缺口后即使样本恢复，也不跨越缺口积分航向，且当拍仍按 IMU_LOST 安全停驱 */
    cut = false;
    fake_imu_ok = true;
    fake_gyro[2] = 1500;
    Vehicle gap_imu = {0};
    gap_imu.camera_ready = gap_imu.imu_seen = true;
    gap_imu.bias_samples = 32;
    gap_imu.imu_ms = fake_ms;
    gap_imu.last_tick = fake_ms;
    gap_imu.next_tick = fake_ms + WHEEL_PERIOD_MS;
    gap_imu.fan_ramp_ms = FAN_LEAD_MS;
    gap_imu.fan_duty = FAN_RUN_PERMILLE;
    gap_imu.yaw_cdps = 1500;
    gap_imu.view = clean_view;
    gap_imu.route.phase = STRAIGHT;
    gap_imu.last_decision = fake_ms;
    gap_imu.fresh_view_ms = fake_ms;
    route_plan_init(&gap_imu.plan, MYGO_NUMBERED_PHOTO_PLAN, MYGO_NUMBERED_PHOTO_STEP_COUNT, 0, 0);
    fake_ms += 150u;
    gap_imu.last_decision = fake_ms - WHEEL_PERIOD_MS;
    gap_imu.fresh_view_ms = fake_ms;
    tick(&gap_imu);
    assert(gap_imu.route.phase == FAULT && gap_imu.route.fault == IMU_LOST);
    assert(gap_imu.route.heading_mdeg == 0 && gap_imu.heading_remainder == 0);
    fake_gyro[2] = 0;

    /* 8. 验证 T2: 预步旧帧与错世代包不得污染 photo_view；跨步双场主线平滑延续而路口按步号隔离 */
    cut = false;
    control_trace_count = 0u;
    control_trace_frozen = false;
    Vehicle step_guard = {0};
    step_guard.reset_gen = 7u;
    step_guard.camera_ready = step_guard.imu_seen = true;
    step_guard.bias_samples = 32;
    step_guard.imu_ms = fake_ms;
    step_guard.last_tick = fake_ms;
    step_guard.next_tick = fake_ms + WHEEL_PERIOD_MS;
    step_guard.fan_ramp_ms = FAN_LEAD_MS;
    step_guard.fan_duty = FAN_RUN_PERMILLE;
    step_guard.view = clean_view;
    step_guard.photo_view = clean_view;
    step_guard.route.phase = STRAIGHT;
    step_guard.last_decision = fake_ms;
    step_guard.fresh_view_ms = fake_ms;
    step_guard.photo_step_since_ms = fake_ms;
    step_guard.photo_line_ms = step_guard.photo_view_ms = fake_ms;
    route_plan_init(&step_guard.plan, MYGO_NUMBERED_PHOTO_PLAN, MYGO_NUMBERED_PHOTO_STEP_COUNT, 0, 0);
    step_guard.plan.step_idx = 2;
    step_guard.last_mbox_seq = vision_mbox.published_seq;
    for (int n = 0; n < 40 / WHEEL_PERIOD_MS; ++n) {
        fake_ms += WHEEL_PERIOD_MS;
        step_guard.imu_ms = step_guard.fresh_view_ms = fake_ms;
        step_guard.photo_line_ms = step_guard.photo_view_ms = fake_ms;
        control_tick(&step_guard, fake_ms);
    }
    assert(control_trace_count > 0u && !control_trace_frozen);
    uint32_t last_idx = (control_trace_count - 1u) % CONTROL_TRACE_CAPACITY;
    assert(control_trace[last_idx].target[0] > 0 && control_trace[last_idx].duty[0] > 0);
    VisionPacket stale_step_pkt = {
        .captured = true, .cam_sequence = 500u, .photo_step = 1, .reset_gen = 7u,
        .completed_ms = fake_ms, .observed_ms = step_guard.photo_step_since_ms - 10u,
        .support_ms = step_guard.photo_step_since_ms - 25u,
        .view = {1, 57, 57, -1, -1, -1, 160, 60},
    };
    vision_mailbox_publish(&vision_mbox, &stale_step_pkt);
    consume_vision_mailbox(&step_guard, fake_ms);
    assert(step_guard.photo_view.near_x == STRAIGHT_CENTRE_X);
    VisionPacket wrong_epoch_pkt = stale_step_pkt;
    wrong_epoch_pkt.cam_sequence = 501u;
    wrong_epoch_pkt.photo_step = 2;
    wrong_epoch_pkt.observed_ms = fake_ms;
    wrong_epoch_pkt.support_ms = fake_ms;
    wrong_epoch_pkt.reset_gen = 99u;
    vision_mailbox_publish(&vision_mbox, &wrong_epoch_pkt);
    consume_vision_mailbox(&step_guard, fake_ms);
    assert(step_guard.photo_view.near_x == STRAIGHT_CENTRE_X);

    /* 跨步双场主线（support_ms 早于 photo_step_since_ms，或 photo_step 滞后但 observed_ms 已进入新步）平滑延续且不触发旧步路口 */
    VisionPacket cross_pair_pkt = {
        .captured = true, .cam_sequence = 502u, .photo_step = 2, .reset_gen = 7u,
        .completed_ms = fake_ms, .observed_ms = fake_ms,
        .support_ms = step_guard.photo_step_since_ms - 10u,
        .view = {1, 49, 49, -1, -1, -1, 160, 60},
    };
    vision_mailbox_publish(&vision_mbox, &cross_pair_pkt);
    consume_vision_mailbox(&step_guard, fake_ms);
    assert(step_guard.photo_view.near_x == 49 && step_guard.photo_line_ms == cross_pair_pkt.support_ms);

    VisionPacket lagging_step_pkt = {
        .captured = true, .cam_sequence = 503u, .photo_step = 1, .reset_gen = 7u,
        .completed_ms = fake_ms, .observed_ms = fake_ms, .support_ms = fake_ms,
        .view = {1, 50, 50, -1, -1, -1, 160, 60},
        .junction = {.detected = 1, .cx = 50, .cy = 40, .ports = PORT_DOWN | PORT_LEFT, .clear_ports = PORT_UP, .confidence = 90},
    };
    vision_mailbox_publish(&vision_mbox, &lagging_step_pkt);
    consume_vision_mailbox(&step_guard, fake_ms);
    assert(step_guard.photo_view.near_x == 50 && step_guard.plan.photo.phase == PHOTO_STRAIGHT);

    /* 9. 验证 T3: 128 槽位姿环 200 ms 回溯及超隙插值拒收 */
    PoseHistory pose_ring = {0};
    pose_history_reset(&pose_ring);
    assert(POSE_HISTORY_CAPACITY == 128);
    for (uint32_t t = 0; t <= 220u; t += 2u) {
        pose_history_record(&pose_ring, t, (int)t * 10, 0, 1.f);
    }
    PoseSample back200 = {0};
    assert(pose_history_at(&pose_ring, 20u, 2u, &back200) && back200.odo == 200);
    PoseHistory sparse_ring = {0};
    pose_history_reset(&sparse_ring);
    pose_history_record(&sparse_ring, 100u, 1000, 0, 1.f);
    pose_history_record(&sparse_ring, 110u, 1100, 0, 1.f);
    assert(!pose_history_at(&sparse_ring, 105u, 2u, &back200));

    /* 10. 验证 L3/A1/A2: 失线 280 mm/s 兜底与正 dist_mm 不得绕过视距制动护栏 */
    cut = false;
    Vehicle sight_cases = {0};
    sight_cases.camera_ready = sight_cases.imu_seen = true;
    sight_cases.bias_samples = 32;
    sight_cases.imu_ms = fake_ms;
    sight_cases.last_tick = fake_ms;
    sight_cases.next_tick = fake_ms + WHEEL_PERIOD_MS;
    sight_cases.fan_ramp_ms = FAN_LEAD_MS;
    sight_cases.fan_duty = FAN_RUN_PERMILLE;
    sight_cases.route.phase = STRAIGHT;
    sight_cases.photo_gap_ms = 20u;
    sight_cases.photo_uncertainty_ms = 15u;
    sight_cases.photo_line_ms = fake_ms;
    sight_cases.fresh_view_ms = fake_ms;
    const RouteStep positive_dist_step = {
        .action = ROUTE_LEFT, .expected_ports = PORT_DOWN | PORT_LEFT,
        .dist_mm = 1000, .window_before_mm = 250, .window_after_mm = 250,
        .target_heading_mdeg = 90000
    };
    route_plan_init(&sight_cases.plan, &positive_dist_step, 1, 0, 0);
    tick(&sight_cases);
    assert(sight_cases.photo_mean == PHOTO_FALLBACK_MM_S);
    sight_cases.view = clean_view;
    sight_cases.last_decision = fake_ms;
    sight_cases.fresh_view_ms = fake_ms;
    sight_cases.imu_ms = fake_ms;
    tick(&sight_cases);
#if !MYGO_ENABLE_PRIOR_SPEED
    assert(sight_cases.photo_mean > PHOTO_FALLBACK_MM_S && sight_cases.photo_mean <= sight_cap);
#else
    assert(sight_cases.photo_mean > sight_cap);
#endif

    /* 11. 验证 C1/C3/C4/C5: 0.15 rad/s 微调不打满 115‰、紧预算不反转差速、迟拍冻结积分 */
    Vehicle servo_check = {0};
    servo_check.chassis.shaped_mean_mps = 1.0f;
    int small_goal[2] = {0};
    photo_wheel_targets(&servo_check, 1000, 8594, 0, WHEEL_PERIOD_MS, small_goal);
    assert(vehicle_model_wheel_mps(1, small_goal[1]) > vehicle_model_wheel_mps(0, small_goal[0]));
    WheelServoState servo_st = {0};
    WheelServoOutput small_pwm = wheel_servo_update(
        &servo_st,
        vehicle_model_wheel_mps(0, small_goal[0]),
        vehicle_model_wheel_mps(1, small_goal[1]),
        vehicle_model_wheel_mps(0, small_goal[0]),
        vehicle_model_wheel_mps(1, small_goal[1]),
        0.75f, 1.50f, 830.f, 0.002f);
    int duty_l = (int)(1000.f * small_pwm.left_pwm);
    int duty_r = (int)(1000.f * small_pwm.right_pwm);
    assert(duty_r > duty_l && (duty_r - duty_l) < 115);

    WheelServoState tight_st = {0};
    WheelServoOutput tight_pwm = wheel_servo_update(
        &tight_st, 0.149f, 0.157f, 0.0f, 0.0f, 0.75f, 0.160f, 810.f, 0.002f);
    assert(tight_pwm.left_pwm >= 0.f && tight_pwm.right_pwm >= 0.f);
    assert(tight_pwm.left_pwm + tight_pwm.right_pwm <= 0.160f + 1e-5f);
    assert(tight_pwm.right_pwm > tight_pwm.left_pwm);

    WheelServoState late_st = {0};
    WheelServoOutput late_pwm = wheel_servo_update(
        &late_st, 1.0f, 1.0f, 0.5f, 0.5f, 0.75f, 1.50f, 810.f, 0.020f);
    assert(isfinite(late_pwm.left_pwm) && isfinite(late_pwm.right_pwm) && late_st.pending_dt_s == 0.f);
    wheel_servo_accept(&late_st, late_pwm.left_pwm, late_pwm.right_pwm);
    assert(late_st.left.integral == 0.f && late_st.right.integral == 0.f);

    /* 12. 验证 P6 影子几何 turn_path.h 对称性、端点精度及非法入参拒收 */
    TurnPath path_l, path_r, bad_path;
    assert(turn_path_build(&path_l, +1, 250.f, 80.f) == 1);
    assert(turn_path_build(&path_r, -1, 250.f, 80.f) == 1);
    assert(fabsf(path_l.lead_mm - path_r.lead_mm) < 1e-5f &&
           fabsf(path_l.length_mm - path_r.length_mm) < 1e-5f &&
           fabsf(path_l.cutoff_mm - path_r.cutoff_mm) < 1e-5f);
    TurnPathSample mid_l, mid_r, end_l, end_r;
    assert(turn_path_sample(&path_l, 0.5f * path_l.length_mm, &mid_l) == 1);
    assert(turn_path_sample(&path_r, 0.5f * path_r.length_mm, &mid_r) == 1);
    assert(fabsf(mid_l.x_mm - mid_r.x_mm) < 1e-5f &&
           fabsf(mid_l.y_mm + mid_r.y_mm) < 1e-5f &&
           fabsf(mid_l.yaw_rad + mid_r.yaw_rad) < 1e-5f &&
           fabsf(mid_l.curvature_per_mm + mid_r.curvature_per_mm) < 1e-6f);
    assert(turn_path_sample(&path_l, path_l.length_mm, &end_l) == 1);
    assert(turn_path_sample(&path_r, path_r.length_mm, &end_r) == 1);
    assert(fabsf(end_l.x_mm) < 1e-3f && fabsf(end_l.y_mm - path_l.lead_mm) < 1e-3f &&
           fabsf(end_l.yaw_rad - TURN_PATH_HALF_PI_RAD) < 1e-5f);
    assert(fabsf(end_r.x_mm) < 1e-3f && fabsf(end_r.y_mm + path_r.lead_mm) < 1e-3f &&
           fabsf(end_r.yaw_rad + TURN_PATH_HALF_PI_RAD) < 1e-5f);
    assert(turn_path_build(&bad_path, 0, 250.f, 80.f) == 0);
    assert(turn_path_build(&bad_path, 1, 0.f, 80.f) == 0);
    assert(turn_path_build(&bad_path, 1, 250.f, 0.f) == 0);
    assert(turn_path_build(&bad_path, 1, 100.f, 200.f) == 0);

    /* 13. 验证 MyGo 适配改进: 轮速突刺剔除+4ms滤波、内轮优先差速、反向积分快泄、15cm锥桶走廊过滤 */
    WheelLoop obs_w = {0};
    for (int n = 0; n < 5; ++n) wheel_observe(&obs_w, 40, 4000, 2);
    assert(obs_w.speed > 4000 && obs_w.speed <= 5000);
    const int pre_spike = obs_w.speed;
    wheel_observe(&obs_w, 1000, 4000, 2);
    assert(obs_w.speed >= pre_spike && obs_w.speed <= 5000);
    WheelLoop delayed_sample = {0};
    wheel_observe(&delayed_sample, 2273, 4209, 9);
    assert(delayed_sample.last_raw == 60003);
    delayed_sample = (WheelLoop){0};
    wheel_observe(&delayed_sample, -2273, 4209, 9);
    assert(delayed_sample.last_raw == -60003);

    ChassisWheelGoals asym = chassis_tracking_allocate(2.0f, 0.25f, 3.0f);
    assert(fabsf((asym.right - asym.left) - 0.50f) < 1e-5f);
    assert(fabsf(0.5f * (asym.left + asym.right) - 1.85f) < 1e-5f);
    ChassisWheelGoals clamp_asym = chassis_tracking_allocate(0.5f, 0.8f, 3.0f);
    assert(clamp_asym.left >= 0.f && clamp_asym.right <= 3.0f);

    WheelServoState sat_st = {0};
    sat_st.left.integral = 0.08f;
    WheelServoOutput sat_out = wheel_servo_update(&sat_st, 2.0f, 0.f, 0.2f, 0.f, 0.10f, 0.20f, 830.f, 0.002f);
    wheel_servo_accept(&sat_st, sat_out.left_pwm, 0.f);
    assert(fabsf(sat_st.left.integral - 0.08f) < 1e-6f);

    WheelServoState bleed_st = {0};
    bleed_st.left.integral = 0.08f;
    WheelServoOutput bleed_out = wheel_servo_update(&bleed_st, 0.2f, 0.f, 1.8f, 0.f, 0.75f, 1.50f, 830.f, 0.002f);
    assert(bleed_out.left_pwm < 0.f);
    wheel_servo_accept(&bleed_st, bleed_out.left_pwm, 0.f);
    assert(bleed_st.left.integral < 0.08f);

    WheelDirection dir_st = {0};
    int dir_blanked = -1;
    assert(wheel_commutate_ex(&dir_st, 0, 9u, &dir_blanked) == 0 && dir_blanked == 0);
    assert(wheel_commutate_ex(&dir_st, 300, 10u, &dir_blanked) == 300 && dir_blanked == 0);
    assert(wheel_commutate_ex(&dir_st, -250, 11u, &dir_blanked) == 0 && dir_blanked == 1);
    assert(wheel_commutate_ex(&dir_st, -250, 12u, &dir_blanked) == 0 && dir_blanked == 1);
    assert(wheel_commutate_ex(&dir_st, -250, 13u, &dir_blanked) == -250 && dir_blanked == 0);

    /* 验证量化后积分正常增长、单向连续负向钳零、左右独立 2ms 死区及紧预算投影抗饱和 */
    cut = false;
    int zero_d[2] = {0, 0};
    Vehicle quant_v = {0};
    quant_v.camera_ready = quant_v.imu_seen = true;
    quant_v.bias_samples = 32;
    quant_v.fan_ramp_ms = FAN_LEAD_MS;
    quant_v.fan_duty = FAN_RUN_PERMILLE;
    quant_v.duty[0] = quant_v.duty[1] = 400;
    quant_v.wheel_dir[0].sign = quant_v.wheel_dir[1].sign = 1;
    quant_v.chassis.shaped_mean_mps = 0.50f;
    quant_v.route.phase = STRAIGHT;
    quant_v.photo_view = quant_v.view = clean_view;
    quant_v.imu_ms = quant_v.fresh_view_ms = quant_v.photo_line_ms = quant_v.photo_view_ms = fake_ms;
    quant_v.photo_start_ms = fake_ms;
    route_plan_init(&quant_v.plan, MYGO_NUMBERED_PHOTO_PLAN, MYGO_NUMBERED_PHOTO_STEP_COUNT, 0, 0);
    update_wheels(&quant_v, true, zero_d, WHEEL_PERIOD_MS, 810, fake_ms + WHEEL_PERIOD_MS);
    assert(quant_v.duty[0] > 0 && quant_v.duty[1] > 0);
    assert(quant_v.servo.left.integral > 0.f && quant_v.servo.right.integral > 0.f);

    WheelServoState uni_clamp_st = {0};
    WheelServoOutput tiny_neg = wheel_servo_update(&uni_clamp_st, 0.f, 0.f, 0.002f, 0.f, 0.75f, 1.50f, 830.f, 0.002f);
    assert(tiny_neg.left_pwm < 0.f && (int)(1000.f * tiny_neg.left_pwm) == 0);
    float uni_applied_l = tiny_neg.left_pwm < 0.f ? 0.f : tiny_neg.left_pwm;
    WheelDirection uni_dir = {0};
    int uni_blanked = -1;
    assert(wheel_commutate_ex(&uni_dir, (int)(1000.f * uni_applied_l), 20u, &uni_blanked) == 0 && uni_blanked == 0);
    wheel_servo_accept(&uni_clamp_st, uni_applied_l, 0.f);
    assert(uni_clamp_st.left.integral < 0.f);

    WheelServoState neg_sat_st = {0};
    neg_sat_st.left.integral = -0.05f;
    WheelServoOutput big_neg = wheel_servo_update(&neg_sat_st, 0.1f, 0.f, 1.5f, 0.f, 0.75f, 1.50f, 830.f, 0.002f);
    assert(big_neg.left_pwm < -0.01f);
    wheel_servo_accept(&neg_sat_st, big_neg.left_pwm < 0.f ? 0.f : big_neg.left_pwm, 0.f);
    assert(fabsf(neg_sat_st.left.integral - (-0.05f)) < 1e-6f);

    Vehicle ind_v = {0};
    ind_v.camera_ready = ind_v.imu_seen = true;
    ind_v.bias_samples = 32;
    ind_v.fan_ramp_ms = FAN_LEAD_MS;
    ind_v.fan_duty = FAN_RUN_PERMILLE;
    ind_v.duty[0] = ind_v.duty[1] = 400;
    ind_v.wheel_dir[0].sign = ind_v.wheel_dir[1].sign = 1;
    ind_v.chassis.shaped_mean_mps = 0.05f;
    ind_v.chassis.turn_weight = 1.0f;
    ind_v.route.phase = PIVOT;
    ind_v.photo_view = ind_v.view = clean_view;
    ind_v.imu_ms = ind_v.fresh_view_ms = ind_v.photo_line_ms = ind_v.photo_view_ms = 98u;
    ind_v.photo_start_ms = 90u;
    route_plan_init(&ind_v.plan, MYGO_NUMBERED_PHOTO_PLAN, MYGO_NUMBERED_PHOTO_STEP_COUNT, 0, 0);
    ind_v.plan.photo.phase = PHOTO_PIVOT;
    ind_v.plan.photo.phase_start_ms = 90u;
    ind_v.plan.photo.direction = 1;
    ind_v.plan.photo.exit_heading_mdeg = 90000;
    update_wheels(&ind_v, true, zero_d, WHEEL_PERIOD_MS, 810, 100u);
    assert(ind_v.duty[0] == 0 && ind_v.duty[1] > 0);
    assert(ind_v.servo.left.integral == 0.f && ind_v.servo.right.integral > 0.f);

    Vehicle bud_v = {0};
    bud_v.camera_ready = bud_v.imu_seen = true;
    bud_v.bias_samples = 32;
    bud_v.fan_ramp_ms = FAN_LEAD_MS;
    bud_v.fan_duty = FAN_RUN_PERMILLE;
    bud_v.duty[0] = bud_v.duty[1] = 40;
    bud_v.wheel_dir[0].sign = bud_v.wheel_dir[1].sign = 1;
    bud_v.chassis.shaped_mean_mps = 0.80f;
    bud_v.route.phase = STRAIGHT;
    bud_v.photo_view = bud_v.view = clean_view;
    bud_v.imu_ms = bud_v.fresh_view_ms = bud_v.photo_line_ms = bud_v.photo_view_ms = 100u;
    bud_v.photo_start_ms = 90u;
    bud_v.servo.left.integral = 0.04f;
    bud_v.servo.right.integral = 0.04f;
    route_plan_init(&bud_v.plan, MYGO_NUMBERED_PHOTO_PLAN, MYGO_NUMBERED_PHOTO_STEP_COUNT, 0, 0);
    update_wheels(&bud_v, true, zero_d, WHEEL_PERIOD_MS, 740, 102u);
    assert(abs_int(bud_v.duty[0]) + abs_int(bud_v.duty[1]) <= 104);
    assert(fabsf(bud_v.servo.left.integral - 0.04f) < 1e-6f);
    assert(fabsf(bud_v.servo.right.integral - 0.04f) < 1e-6f);

    TurnPath corridor_ok;
    assert(turn_path_build(&corridor_ok, 1, 130.f, 40.f) == 1);
    assert(turn_path_within_corridor(&corridor_ok, TURN_PATH_MAX_CUTOFF_MM) == 1);
    assert(turn_path_within_corridor(&path_l, TURN_PATH_MAX_CUTOFF_MM) == 0);

    /* 14. 验证去互锁单向动力学模型: 直道/弯道带偏航不坍缩、摩擦圆减速率、风机先行清零与目标隔离 */
    const float wheel_max_mps = fminf(vehicle_model_wheel_mps(0, MAX_WHEEL_SPEED),
                                      vehicle_model_wheel_mps(1, MAX_WHEEL_SPEED));
    const float expected_ramp_mps = fminf(1.022f, wheel_max_mps);
    const float ground_scale = vm_ground_scale(.001f * FAN_RUN_PERMILLE);
    const int yaw_rates_deg_s[] = {0, 5, 10, 20, -20};
    for (unsigned r = 0; r < sizeof yaw_rates_deg_s / sizeof yaw_rates_deg_s[0]; ++r) {
        const int yaw_mdeg_s = yaw_rates_deg_s[r] * 1000;
        const float diff_mag = fabsf(COURSE_HALF_TRACK_M * pose_radians(yaw_mdeg_s));

        Vehicle straight_v = {0};
        straight_v.photo_phase = PHOTO_STRAIGHT;
        int straight_goal[2] = {0};
        for (int n = 0; n < 1000; ++n)
            photo_wheel_targets(&straight_v, 1022, yaw_mdeg_s, yaw_mdeg_s, 2, straight_goal);
        const float straight_alloc_mean = 0.5f * (
            vehicle_model_wheel_mps(0, straight_goal[0]) +
            vehicle_model_wheel_mps(1, straight_goal[1]));
        const float expected_straight_alloc = fmaxf(diff_mag, fminf(expected_ramp_mps / ground_scale, wheel_max_mps - diff_mag));
        assert(fabsf(straight_v.chassis.shaped_mean_mps - expected_ramp_mps) < 1e-4f);
        assert(fabsf(straight_alloc_mean - expected_straight_alloc) < 0.005f);

        Vehicle pivot_v = {0};
        pivot_v.photo_phase = PHOTO_PIVOT;
        int pivot_goal[2] = {0};
        for (int n = 0; n < 1000; ++n)
            photo_wheel_targets(&pivot_v, 1022, yaw_mdeg_s, yaw_mdeg_s, 2, pivot_goal);
        const float pivot_alloc_mean = 0.5f * (
            vehicle_model_wheel_mps(0, pivot_goal[0]) +
            vehicle_model_wheel_mps(1, pivot_goal[1]));
        const float expected_pivot_alloc = fminf(expected_ramp_mps / ground_scale, wheel_max_mps - diff_mag);
        assert(fabsf(pivot_v.chassis.shaped_mean_mps - expected_ramp_mps) < 1e-4f);
        assert(fabsf(pivot_alloc_mean - expected_pivot_alloc) < 0.005f);
    }

    /* 15. 验证单向保守域与双向高能域可行域投影边界（无外轮超速、双向允许内轮反转收弯） */
    ChassisTracker uni_trk = {0};
    uni_trk.shaped_mean_mps = 0.6f;
    ChassisWheelGoals uni_g = chassis_tracking_step(&uni_trk, &(ChassisTrackInput){
        .target_mean_mps = 0.6f, .yaw_ref_rad_s = 12.f, .yaw_meas_rad_s = 0.f,
        .wheel_max_mps = 1.0f, .accel_mps2 = 4.f, .dt_s = 0.002f,
        .asym_weight = 0.f, .turning = 1, .allow_reverse = 0, .ground_scale = 1.0f
    });
    assert(uni_g.left >= -1e-5f && uni_g.right <= 1.0f + 1e-5f);

    ChassisTracker bi_trk = {0};
    bi_trk.shaped_mean_mps = 0.4f;
    ChassisWheelGoals bi_g = chassis_tracking_step(&bi_trk, &(ChassisTrackInput){
        .target_mean_mps = 0.4f, .yaw_ref_rad_s = 8.f, .yaw_meas_rad_s = 0.f,
        .wheel_max_mps = 1.5f, .accel_mps2 = 4.f, .dt_s = 0.002f,
        .asym_weight = 0.f, .turning = 1, .allow_reverse = 1, .ground_scale = 1.0f
    });
    assert(bi_g.left < 0.f && fabsf(bi_g.left) <= 1.5f + 1e-5f && fabsf(bi_g.right) <= 1.5f + 1e-5f);

    ChassisTracker parking = {.shaped_mean_mps = .4f};
    ChassisWheelGoals parking_goals = chassis_tracking_step(&parking, &(ChassisTrackInput){
        .target_mean_mps = .4f, .yaw_ref_rad_s = 8.f, .wheel_max_mps = 1.5f,
        .braking_to_stop = 1, .allow_reverse = 1, .ground_scale = 1.f, .dt_s = .002f
    });
    assert(parking_goals.left >= 0.f && parking_goals.right >= 0.f);
    assert(fabsf(.5f * (parking_goals.left + parking_goals.right) - .4f) < 1e-5f);
    assert(wheel_servo_forward_brake(-.2f, 5.f) < 0.f);
    assert(wheel_servo_forward_brake(-.2f, -.5f) == 0.f);

    Vehicle iso_v = {0};
    iso_v.photo_phase = PHOTO_STRAIGHT;
    int iso_goal[2] = {0};
    for (int n = 0; n < 1000; ++n)
        photo_wheel_targets(&iso_v, 1022, 0, 0, 2, iso_goal);
    assert(fabsf(iso_v.chassis.shaped_mean_mps - expected_ramp_mps) < 1e-4f);
    iso_v.target[0] = iso_v.target[1] = 0;
    assert(fabsf(iso_v.chassis.shaped_mean_mps - expected_ramp_mps) < 1e-4f);
    photo_wheel_targets(&iso_v, 1022, 0, 0, 2, iso_goal);
    assert(fabsf(iso_v.chassis.shaped_mean_mps - expected_ramp_mps) < 1e-4f);

    const float pre_brake = iso_v.chassis.shaped_mean_mps;
    photo_wheel_targets(&iso_v, 450, 0, 0, 2, iso_goal);
    assert(iso_v.chassis.shaped_mean_mps < pre_brake && iso_v.chassis.shaped_mean_mps > 0.450f);
    for (int n = 0; n < 200; ++n)
        photo_wheel_targets(&iso_v, 450, 0, 0, 2, iso_goal);
    assert(fabsf(iso_v.chassis.shaped_mean_mps - 0.450f) < 1e-4f);
    photo_wheel_targets(&iso_v, 0, 0, 0, 2, iso_goal);
    assert(iso_v.chassis.shaped_mean_mps == 0.f && iso_goal[0] == 0 && iso_goal[1] == 0);

    cut = false;
    Vehicle hold_v = {0};
    hold_v.camera_ready = hold_v.imu_seen = true;
    hold_v.bias_samples = 32;
    hold_v.imu_ms = fake_ms;
    hold_v.last_tick = fake_ms;
    hold_v.next_tick = fake_ms + WHEEL_PERIOD_MS;
    hold_v.route.phase = STRAIGHT;
    hold_v.view = hold_v.photo_view = clean_view;
    hold_v.photo_line_ms = hold_v.photo_view_ms = hold_v.fresh_view_ms = fake_ms;
    route_plan_init(&hold_v.plan, MYGO_NUMBERED_PHOTO_PLAN, MYGO_NUMBERED_PHOTO_STEP_COUNT, 0, 0);
    for (int n = 0; n < 5; ++n) {
        hold_v.wheel[0].speed = hold_v.wheel[1].speed = 10000;
        hold_v.imu_ms = hold_v.photo_line_ms = hold_v.photo_view_ms = hold_v.fresh_view_ms = fake_ms;
        tick(&hold_v);
        assert(hold_v.fan_ramp_ms < FAN_LEAD_MS);
        assert(hold_v.chassis.shaped_mean_mps == 0.f);
        assert(hold_v.duty[0] == 0 && hold_v.duty[1] == 0);
        assert(output[0] == 0 && output[1] == 0);
    }

    /* 16. 验证误差连续限速、短时断线缓冲平滑降速与 440 ms 硬切保留 */
    assert(fabsf(vm_error_speed_cap(0.008f, 0.05f, 0.28f, 2.50f) - 2.50f) < 1e-5f);
    const float mid_cap = vm_error_speed_cap(0.030f, 0.05f, 0.28f, 2.50f);
    assert(mid_cap > 0.28f && mid_cap < 2.50f);
    assert(fabsf(vm_error_speed_cap(0.060f, 0.05f, 0.28f, 2.50f) - 0.28f) < 1e-5f);

    cut = false;
    Vehicle glitch_v = {0};
    glitch_v.camera_ready = glitch_v.imu_seen = true;
    glitch_v.bias_samples = 32;
    glitch_v.imu_ms = glitch_v.last_tick = fake_ms;
    glitch_v.next_tick = fake_ms + WHEEL_PERIOD_MS;
    glitch_v.fan_ramp_ms = FAN_LEAD_MS;
    glitch_v.fan_duty = FAN_RUN_PERMILLE;
    glitch_v.route.phase = STRAIGHT;
    glitch_v.view = glitch_v.photo_view = clean_view;
    glitch_v.last_decision = glitch_v.fresh_view_ms = glitch_v.photo_line_ms = glitch_v.photo_view_ms = fake_ms;
    glitch_v.photo_gap_ms = 20u;
    route_plan_init(&glitch_v.plan, MYGO_NUMBERED_PHOTO_PLAN, MYGO_NUMBERED_PHOTO_STEP_COUNT, 0, 0);
    tick(&glitch_v);
    const int on_line_mean = glitch_v.photo_mean;
    assert(on_line_mean > PHOTO_FALLBACK_MM_S);

    /* 模拟元器件遮挡导致 60 ms 短暂丢线（仍在 120 ms 宽限窗内且航向稳定），车速不应陡降到 280 mm/s */
    glitch_v.view.valid = 0;
    glitch_v.photo_view.valid = 0;
    fake_ms += 60u;
    glitch_v.imu_ms = glitch_v.fresh_view_ms = glitch_v.photo_view_ms = fake_ms;
    control_tick(&glitch_v, fake_ms);
    const int glitch_60_mean = glitch_v.photo_mean;
    assert(glitch_60_mean > PHOTO_FALLBACK_MM_S);

    Vehicle offset_glitch = glitch_v;
    offset_glitch.have_lane_fit = true;
    offset_glitch.lane_offset_m = .050f;
    int offset_goal[2] = {0};
    photo_control(&offset_glitch, fake_ms, WHEEL_PERIOD_MS, 810, offset_goal);
    assert(offset_glitch.photo_mean <= PHOTO_FALLBACK_MM_S);

    /* 超过 120 ms 宽限窗后（280 ms）随时间平滑斜坡回落，未突变到 280 mm/s；超 440 ms 触发 NO_LINE */
    fake_ms += 220u;
    glitch_v.imu_ms = glitch_v.fresh_view_ms = glitch_v.photo_view_ms = fake_ms;
    control_tick(&glitch_v, fake_ms);
    assert(glitch_v.photo_mean > PHOTO_FALLBACK_MM_S && glitch_v.photo_mean < glitch_60_mean);
    fake_ms += 200u;
    glitch_v.imu_ms = glitch_v.fresh_view_ms = glitch_v.photo_view_ms = fake_ms;
    control_tick(&glitch_v, fake_ms);
    assert(glitch_v.route.phase == FAULT && glitch_v.route.fault == NO_LINE);

#if MYGO_ENABLE_PRIOR_SPEED && MYGO_HIGH_SPEED_MODE
    /* 17. 验证先验长直道解除 376 mm 视距锁与 DRS 负压直/弯调度 */
    cut = false;
    Vehicle drs_v = {0};
    drs_v.camera_ready = drs_v.imu_seen = true;
    drs_v.bias_samples = 32;
    drs_v.imu_ms = drs_v.last_tick = fake_ms;
    drs_v.next_tick = fake_ms + WHEEL_PERIOD_MS;
    drs_v.fan_ramp_ms = FAN_LEAD_MS;
    drs_v.fan_duty = MYGO_FAN_CORNER_PERMILLE;
    drs_v.route.phase = STRAIGHT;
    drs_v.view = drs_v.photo_view = clean_view;
    drs_v.last_decision = drs_v.fresh_view_ms = drs_v.photo_line_ms = drs_v.photo_view_ms = fake_ms;
    drs_v.photo_gap_ms = 20u;
    drs_v.photo_uncertainty_ms = 10u;
    const RouteStep drs_plan[2] = {
        {ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, 2200, 200, 200, 90000, 0, 0},
        {ROUTE_STOP, 0, SEG_NONE, 500, 0, 0, 90000, 0, 0},
    };
    route_plan_init(&drs_v.plan, drs_plan, 2, 0, 0);
    drs_v.wheel[0].speed = 25000;
    drs_v.wheel[1].speed = 25000;
    tick(&drs_v);
    assert(drs_v.photo_mean > 1800);
#if MYGO_ENABLE_DRS
    assert(drs_v.fan_target == MYGO_FAN_DRS_PERMILLE);
    drs_v.count[0] = mygo_mm_to_counts(1750) * LEFT_COUNTS_PER_REV / RIGHT_COUNTS_PER_REV;
    drs_v.count[1] = mygo_mm_to_counts(1750);
    drs_v.last_decision = fake_ms;
    drs_v.fresh_view_ms = fake_ms;
    tick(&drs_v);
    assert(drs_v.fan_target == MYGO_FAN_CORNER_PERMILLE);
#endif
#endif

    puts("PASS: 2/5 ms scheduler, dual-core Ping-Pong mailbox, stationary calibration, S3 start, fan lead, expiry cut, photo route control, NO_LINE & TILT_LIMIT protection, stale and duplicate frames");
    return 0;
}
