/**
 * @file test_vehicle_app.c
 * @brief 主机调度与安全互锁单元测试：使用模拟板级输入验证 vehicle_app.c 行为。
 */
#include <assert.h>
#include <stdio.h>

#include "../app/vehicle_app.c"

/* ==================== 模拟板级驱动桩 ==================== */
static uint32_t fake_ms;
static bool fake_expired, fake_key, cut;
static uint32_t fake_frame, fake_completed;
static int fake_delta[2];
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
    accel[0] = accel[1] = 0;
    accel[2] = 1000;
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

    test.route.phase = STRAIGHT;
    test.route.left_command = test.route.right_command = 3000;
    for (int n = 0; n < FAN_LEAD_MS / WHEEL_PERIOD_MS; ++n) {
        tick(&test);
        assert(output[0] == 0 && output[1] == 0);
    }
    assert(output[2] == FAN_RUN_PERMILLE);
    test.fresh_view_ms = fake_ms;
    tick(&test);
    assert(output[0] > 0 && output[1] > 0);
    fake_expired = true;
    tick(&test);
    assert(cut && output[0] == 0 && output[1] == 0 && output[2] == 0);
    assert(test.route.phase == FAULT && test.route.fault == DRIVE_EXPIRED);

    /* 2. 验证目标转速斜率限制（低速 +6 rev/s^2 -> 29 mrps；高速 +35 rev/s^2 -> 174 mrps） */
    int shaped[2] = {8000, 8000}, last_target[2] = {0, 0}, settle = 0;
    RouteView clean_view = {1, STRAIGHT_CENTRE_X, STRAIGHT_CENTRE_X, -1, -1, -1, 160, 60};
    shape_wheel_targets(shaped, last_target, 5, 1, clean_view, 0, &settle);
#if MYGO_HIGH_SPEED_MODE
    assert(settle == 0 && shaped[0] == 174 && shaped[1] == 174);
#else
    assert(settle == 0 && shaped[0] == 29 && shaped[1] == 29);
#endif

    /* 3. 验证丢线 guide_limit 航向保持桥接与 5 ms 提前进弯 (APPROACH -> PIVOT) */
    cut = false;
    fake_expired = false;
    Vehicle bridge = {0};
    bridge.camera_ready = bridge.imu_seen = true;
    bridge.bias_samples = 32;
    bridge.imu_ms = fake_ms;
    bridge.last_tick = fake_ms;
    bridge.next_tick = fake_ms + WHEEL_PERIOD_MS;
    bridge.fan_ramp_ms = FAN_LEAD_MS;
    bridge.fan_duty = FAN_RUN_PERMILLE;
    bridge.view = clean_view;
    enter_phase(&bridge.route, STRAIGHT, 0, 0);
    remember_heading(&bridge.route, clean_view, 0);
    bridge.route.left_command = bridge.route.right_command = GAP_SPEED;
    bridge.route.misses = 1;
    bridge.fresh_view_ms = fake_ms;
    tick(&bridge);
    assert(bridge.guide_cut == 0 && output[0] > 0 && output[1] > 0);
    fake_ms += BRIDGE_MS;
    bridge.imu_ms = fake_ms;
    tick(&bridge);
    assert(bridge.guide_cut == 2 && bridge.target[0] == 0 && bridge.target[1] == 0);

    enter_phase(&bridge.route, APPROACH, 0, 0);
    bridge.route.approach_count = 100;
    bridge.fresh_view_ms = fake_ms;
    fake_delta[0] = fake_delta[1] = 100;
    tick(&bridge);
    assert(bridge.route.phase == PIVOT);
    fake_delta[0] = fake_delta[1] = 0;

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
    ControlHint h_in = {STRAIGHT, 2, 100, 180000, 90000, 50000, 0, 200, 48000, 180000, 0, 1, fake_ms, 99u, true};
    ControlHint h_out = {0};
    control_hint_publish(&hbox, &h_in);
    assert(control_hint_read(&hbox, &h_out));
    assert(h_out.corners == 2 && h_out.exit_lock_ms == 200 && h_out.camera_ready);

    puts("PASS: 2/5 ms scheduler, dual-core Ping-Pong mailbox, stationary calibration, fan lead, expiry cut, target shaping, guide bridge, approach pivot, stale and duplicate frames");
    return 0;
}
