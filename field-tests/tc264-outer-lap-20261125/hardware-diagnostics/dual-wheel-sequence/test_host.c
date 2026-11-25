/* PC-only peripheral model for wheel.c. No DAP, serial port or USB access. */
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
#define WHEEL_HOST_TEST 1
#define REG(a) bench_read(a)
#define NOW bench_time()
#define BOX (&mailbox)
#define WAIT_ARM() bench_arm()
#define DISABLE_INTERRUPTS() ((void)0)
#define FINISH() longjmp(finished, 1)
static struct control mailbox;
static jmp_buf finished;
static unsigned bench_time(void), bench_read(unsigned);
static void panel_label(unsigned), panel_start(void), delay_ticks(unsigned);
static void drive(unsigned), bench_arm(void);
#include "wheel.c"

enum scenario { NORMAL, WRONG, STALLED, LINK_LOSS, LOW_VOLTAGE, CANCELLED, SLOW_COAST, FAST_COAST };
static enum scenario scenario;
static unsigned ticks, pads, left, right, armed, label, controls, physical_wiring;
static unsigned display_count, displays[16], last_heartbeat, pulses, errors_expected;
static unsigned first_pulse[7], last_pulse[7], seen[7], display_time[16];
static unsigned last_coast_tick;

static unsigned bench_time(void) {
    ticks += 100;
    if (label == PAUSE && ticks - last_coast_tick >= 10 * MS) {
        if (scenario == SLOW_COAST) left += 2;
        if (scenario == FAST_COAST) left += 20;
        last_coast_tick = ticks;
    }
    if (armed && scenario != LINK_LOSS && ticks - last_heartbeat >= 50 * MS) {
        ++mailbox.heartbeat; last_heartbeat = ticks;
    }
    if (scenario == CANCELLED && pulses > 45) mailbox.response = 0;
    return ticks;
}
static unsigned bench_read(unsigned address) {
    switch (address) {
        case 0xf003b118u: return 0x80808000;
        case 0xf003b11cu: return 0x80;
        case 0xf00207acu: return 0x80b00000u | ((scenario == LOW_VOLTAGE && pulses > 45) ? 700 : 960);
        case 0xf0002e18u: return 0x1149;
        case 0xf0002e20u: return 0x149;
        case 0xf0002e3cu: return left & 65535;
        case 0xf0002e44u: return right & 65535;
        case 0xf003b100u: case 0xf003b124u: return pads;
        case 0xf0002e00u: case 0xf0002e04u: case 0xf003a218u:
        case 0xf003a018u: case 0xf003c010u: return 0;
        default: assert(0); return 0;
    }
}
static void bench_arm(void) {
    assert(!armed && !pads && mailbox.response == 0 && mailbox.command == 0);
    assert(mailbox.version == 0x57484c31u && mailbox.stage == READY && mailbox.challenge);
    mailbox.mapping = controls; mailbox.command = SEQUENCE;
    mailbox.response = mailbox.challenge ^ HOST_KEY; mailbox.heartbeat = 1;
    armed = 1; last_heartbeat = ticks;
}
static void delay_ticks(unsigned duration) { ticks += duration; }
static void panel_start(void) { assert(!pads); }
static void panel_label(unsigned index) {
    assert(!pads && display_count < 16);
    displays[display_count] = label = index; display_time[display_count++] = ticks;
}
static void drive(unsigned value) {
    unsigned before = pads;
    pads = (before | (value & 65535)) & ~(value >> 16);
    unsigned active = pads & (LEFT_PWM | RIGHT_PWM);
    if (!active || active == (before & (LEFT_PWM | RIGHT_PWM))) return;
    assert(armed && label >= 1 && label <= 6);
    static const unsigned expected[] = {0,LEFT_PWM,LEFT_PWM,RIGHT_PWM,RIGHT_PWM,
                                         LEFT_PWM|RIGHT_PWM,LEFT_PWM|RIGHT_PWM};
    assert(active == expected[label]);
    unsigned dl = (physical_wiring & 1) ? DIR_B : DIR_A;
    unsigned dr = (physical_wiring & 1) ? DIR_A : DIR_B;
    int forward_l = !!(pads & dl) == !!(physical_wiring & 2);
    int forward_r = !!(pads & dr) == !!(physical_wiring & 4);
    if (scenario != STALLED && (active & LEFT_PWM)) left += forward_l ? -3 : 3;
    if (scenario != STALLED && (active & RIGHT_PWM)) right += forward_r ? 3 : -3;
    if (!seen[label]++) first_pulse[label] = ticks;
    last_pulse[label] = ticks;
    ++pulses;
}
static void run(enum scenario selected, unsigned map, unsigned expected_error) {
    scenario = selected; controls = map; errors_expected = expected_error;
    physical_wiring = scenario == WRONG ? (controls ^ 2) : controls;
    pads = armed = pulses = display_count = 0; ticks = 0xfa000001u;
    left = right = 32768; memset(seen, 0, sizeof seen);
    memset(&mailbox, 0xff, sizeof mailbox); /* stale arm data on debugger entry */
    if (!setjmp(finished)) wheel_entry();
    assert(mailbox.done && mailbox.error == errors_expected && !mailbox.response && !pads);
    if (scenario == NORMAL || scenario == SLOW_COAST) {
        static const unsigned wanted[] = {0,1,7,2,7,3,7,4,7,5,7,6,8};
        assert(display_count == 13 && !memcmp(wanted, displays, sizeof wanted));
        for (unsigned s = 1; s <= 6; ++s) {
            unsigned duration = last_pulse[s] - first_pulse[s];
            assert(duration > 4997 * MS && duration < 5001 * MS);
            if (s < 6) {
                unsigned rest = display_time[2*s+1] - display_time[2*s];
                assert(rest >= 2000 * MS && rest < 2001 * MS);
            }
        }
    } else if (scenario == FAST_COAST) {
        assert(display_count == 4 && displays[2] == PAUSE && displays[3] == ABORTED);
        assert(display_time[3]-display_time[2] >= 2900*MS);
    } else {
        assert(displays[display_count-1] == ABORTED && display_count == 3);
#ifdef LIFTED_FULL_RUN
        assert(last_pulse[1] - first_pulse[1] < (scenario == STALLED ? 503u : 500u) * MS);
#else
        assert(last_pulse[1] - first_pulse[1] < 500 * MS);
#endif
    }
}
int main(void) {
    for (unsigned map = 0; map < 8; ++map) run(NORMAL, map, OK);
    run(WRONG, 0, WRONG_DIRECTION); run(STALLED, 0, STALL);
    run(LINK_LOSS, 0, NO_HOST); run(LOW_VOLTAGE, 0, VOLTAGE); run(CANCELLED, 0, NO_HOST);
#ifdef LIFTED_FULL_RUN
    run(SLOW_COAST, 0, OK); run(FAST_COAST, 0, STILL_MOVING);
    puts("PASS: slow coast completes all phases; sustained fast motion with zero output stops after 2.9 s.");
#endif
    puts("PASS: 8 wiring/polarity combinations, six timed phases, five 2 s rests and IPS labels.");
    puts("PASS: stale command cleared, timer wrap, reverse response, stall, link loss, low supply and cancellation.");
    return 0;
}
