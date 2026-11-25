/* Manually entered bench module. It has no reset vector or startup hook.
 * CPU0 owns the test pins while CPU1 is parked by the bench host.
 * The host prepares the two GPT12 counters and saves the original context. */
typedef unsigned int u32;
#define MS 100000u
#define INLINE static inline __attribute__((always_inline))
#ifndef WHEEL_HOST_TEST
#define REG(address) (*(volatile u32 *)(address))
#define NOW REG(0xf0000010u)
#include "ips.h"
#define BOX ((volatile struct control *)0x70103d00u)
#define WAIT_ARM() ((void)0)
#define DISABLE_INTERRUPTS() __asm__ volatile("disable" ::: "memory")
#define FINISH() do {} while (1)
INLINE void drive(u32 value) { REG(0xf003b104u) = value; }
#endif

enum { LEFT_PWM = 1u << 11, RIGHT_PWM = 1u << 9,
       DIR_A = 1u << 10, DIR_B = 1u << 12, ALL = 0x1e00u };
#define PADS (REG(0xf003b124u) & ALL)
#define LATCH (REG(0xf003b100u) & ALL)
enum { READY = 0, PAUSE = 7, COMPLETE = 8, ABORTED = 9, PROBE_L = 10, PROBE_R = 11 };
enum { OK, IO_MODE, VOLTAGE, ENCODER_MODE, BAD_COMMAND, NO_HOST, PAD_LEVEL,
       PWM_TIMING, WRONG_DIRECTION, STALL, OTHER_WHEEL, STILL_MOVING };
enum { SEQUENCE = 1, PROBE_LEFT = 2, PROBE_RIGHT = 3 };

struct control {
    u32 version, challenge, response, command, mapping, heartbeat, stage, error;
    u32 elapsed_ms, left_counter, right_counter, output, done;
};
#define HOST_KEY 0xb68721d3u

INLINE int battery_ok(void) {
    u32 adc = REG(0xf00207acu);
    u32 value = adc & 65535;
    return (adc & 0x81f00000u) == 0x80b00000u && value >= 813 && value <= 1421;
}
INLINE u32 interfaces(void) {
    if ((REG(0xf003b118u) & 0xf8f8f800u) != 0x80808000u ||
        (REG(0xf003b11cu) & 0xf8u) != 0x80u) return IO_MODE;
    if (!battery_ok()) return VOLTAGE;
    if ((REG(0xf0002e00u) & 3u) || (REG(0xf0002e04u) & 0x33c0u) ||
        (REG(0xf0002e18u) & 0x1fffu) != 0x1149u ||
        (REG(0xf0002e20u) & 0xfbffu) != 0x149u ||
        (REG(0xf003a218u) & 0xf8u) || (REG(0xf003a018u) & 0xf800u) ||
        (REG(0xf003c010u) & 0xf80000f8u)) return ENCODER_MODE;
    return OK;
}
INLINE u32 service(u32 token, u32 *last, u32 *seen) {
    if (BOX->response != token) return NO_HOST;
    u32 heartbeat = BOX->heartbeat;
    if (heartbeat != *last) {
        *last = heartbeat;
        *seen = NOW;
    }
    if (NOW - *seen > 400 * MS) return NO_HOST;
    return battery_ok() ? OK : VOLTAGE;
}
INLINE u32 counter(u32 right) {
    return REG(right ? 0xf0002e44u : 0xf0002e3cu) & 65535u;
}
INLINE int delta(u32 before, u32 after) {
    return (int)((after - before + 32768u) & 65535u) - 32768;
}
INLINE u32 magnitude(int n) { return n < 0 ? (u32)-n : (u32)n; }
INLINE u32 settle(u32 duration, u32 token, u32 *last, u32 *seen) {
    u32 start = NOW, left = counter(0), right = counter(1);
    u32 last_motion = start;
    u32 limit = duration;
#ifdef LIFTED_FULL_RUN
    u32 sample_start = start;
    if (duration == 2000 * MS) limit = 2900 * MS;
#endif
    while (NOW - start < limit) {
        u32 fault = service(token, last, seen);
        if (fault) return fault;
        if (PADS || LATCH) return PAD_LEVEL;
        u32 l = counter(0), r = counter(1);
#ifdef LIFTED_FULL_RUN
        /* About 4,000 counts per marked wheel revolution on this bench.
         * At zero drive, allow backlash and a slow coast. Each 50 ms window
         * is independent: several counts drifting over seconds do not accumulate
         * into a stop fault. A wheel above ~0.2 rev/s still gets time to slow. */
        if (NOW - sample_start >= 50 * MS) {
            if (magnitude(delta(left,l)) > 40 || magnitude(delta(right,r)) > 40)
                last_motion = NOW;
            left = l; right = r; sample_start = NOW;
        }
#else
        if (magnitude(delta(left, l)) > 2 || magnitude(delta(right, r)) > 2) {
            last_motion = NOW; left = l; right = r;
        }
#endif
#ifdef LIFTED_FULL_RUN
        if (NOW-start >= duration && NOW-last_motion >= 150*MS) return OK;
#endif
    }
    return NOW - last_motion >= 150 * MS ? OK : STILL_MOVING;
}
struct step { unsigned char left, right, reverse; };
static const struct step steps[] = {
    {1,0,0}, {1,0,1}, {0,1,0}, {0,1,1}, {1,1,0}, {1,1,1}
};

__attribute__((section(".entry"),used,noreturn)) void wheel_entry(void) {
    DISABLE_INTERRUPTS();
    drive(ALL << 16);
    BOX->version = 0; BOX->response = 0; BOX->command = 0; BOX->mapping = 0;
    BOX->error = 0; BOX->done = 0; BOX->elapsed_ms = 0; BOX->output = 0;
    u32 err = interfaces();
    if (!err && (PADS || LATCH)) err = PAD_LEVEL;
    panel_start(); panel_label(err ? ABORTED : READY);
    BOX->stage = err ? ABORTED : READY;
    u32 challenge = (NOW & 0x7fffffffu) | 1u;
    u32 token = challenge ^ HOST_KEY;
    BOX->challenge = challenge; BOX->version = 0x57484c31u;
    if (!err) {
        while (BOX->response != token) { WAIT_ARM(); }
        u32 cmd = BOX->command, map = BOX->mapping, last = BOX->heartbeat, seen = NOW;
        BOX->command = 0;
        if (cmd < SEQUENCE || cmd > PROBE_RIGHT || (map & ~7u)) err = BAD_COMMAND;
        if (!err) err = interfaces();
        if (!err) err = settle(300 * MS, token, &last, &seen);
        u32 left_dir = (map & 1) ? DIR_B : DIR_A;
        u32 right_dir = (map & 1) ? DIR_A : DIR_B;
        for (u32 s = 0; !err && s < (cmd == SEQUENCE ? 6u : 1u); ++s) {
            u32 left = cmd == SEQUENCE ? steps[s].left : cmd == PROBE_LEFT;
            u32 right = cmd == SEQUENCE ? steps[s].right : cmd == PROBE_RIGHT;
            u32 reverse = cmd == SEQUENCE && steps[s].reverse;
            u32 dirs = (left && (((map >> 1) & 1) ^ reverse) ? left_dir : 0) |
                       (right && (((map >> 2) & 1) ^ reverse) ? right_dir : 0);
            u32 pwm = (left ? LEFT_PWM : 0) | (right ? RIGHT_PWM : 0);
            u32 label = cmd == SEQUENCE ? s + 1 : (left ? PROBE_L : PROBE_R);
            panel_label(label); BOX->stage = label; BOX->elapsed_ms = 0;
            err = service(token, &last, &seen);
            if (err) break;
#ifndef LIFTED_FULL_RUN
            drive(dirs);
            delay_ticks(1000);
            if (PADS != dirs || LATCH != dirs) { err = PAD_LEVEL; break; }
#endif
            u32 prior_l = counter(0), prior_r = counter(1);
            int sum_l = 0, sum_r = 0;
            u32 window_start = NOW, start = NOW;
            u32 duration = cmd == SEQUENCE ? 5000 * MS : 180 * MS;
            while (NOW - start < duration) {
                err = service(token, &last, &seen);
                if (err) break;
#ifdef LIFTED_FULL_RUN
                if (PADS || LATCH) { err = PAD_LEVEL; break; }
                /* Keep *every* unverified harness conductor duty bounded. Set
                 * direction before enable, hold through the falling edge, and
                 * release during the remainder of each period. */
                u32 age_ms = (NOW-start)/MS;
                u32 high_ticks = 8000 + (age_ms < 300 ? age_ms/3 : 100)*100;
                u32 period = NOW;
                drive(dirs); delay_ticks(1000);
                if (PADS != dirs) { err = PAD_LEVEL; break; }
                u32 high_start = NOW;
                drive(pwm); BOX->output = dirs | pwm;
                for (u32 k = 0; k < 5000 && NOW - high_start < 800; ++k) {}
                u32 high_pads = PADS;
                if (high_pads == (dirs | pwm))
                    for (u32 k = 0; k < 32000 && NOW - high_start < high_ticks; ++k) {}
                drive(pwm << 16);
                u32 high_time = NOW - high_start;
                delay_ticks(400); drive(ALL << 16); BOX->output = 0;
                if (high_pads != (dirs | pwm)) { err = PAD_LEVEL; break; }
                if (high_time < high_ticks || high_time > high_ticks+4000) { err = PWM_TIMING; break; }
#else
                if (PADS != dirs) { err = PAD_LEVEL; break; }
                u32 period = NOW;
                drive(pwm); BOX->output = dirs | pwm;
                /* All high intervals have an iteration bound as well as STM timing.
                 * Duty is 8%, 1 kHz, matching the earlier single-wheel trials. */
                for (u32 k = 0; k < 5000 && NOW - period < 800; ++k) {}
                u32 high_pads = PADS;
                if (high_pads == (dirs | pwm))
                    for (u32 k = 0; k < 16000 && NOW - period < 8000; ++k) {}
                drive(pwm << 16); BOX->output = dirs;
                u32 high_time = NOW - period;
                if (high_pads != (dirs | pwm)) { err = PAD_LEVEL; break; }
                if (high_time < 8000 || high_time > 12000) { err = PWM_TIMING; break; }
#endif
                u32 l = counter(0), r = counter(1);
                sum_l += delta(prior_l, l); sum_r += delta(prior_r, r);
                prior_l = l; prior_r = r; BOX->left_counter = l; BOX->right_counter = r;
                if (cmd == SEQUENCE && NOW - window_start >= 250 * MS) {
                    int expected_l = reverse ? sum_l : -sum_l;
                    int expected_r = reverse ? -sum_r : sum_r;
                    if ((left && expected_l < -8) || (right && expected_r < -8)) err = WRONG_DIRECTION;
#ifdef LIFTED_FULL_RUN
                    else if (age_ms >= 450 && ((left && expected_l < 4) || (right && expected_r < 4))) err = STALL;
#else
                    else if ((left && expected_l < 4) || (right && expected_r < 4)) err = STALL;
#endif
                    else if ((!left && magnitude(sum_l) > 32) || (!right && magnitude(sum_r) > 32)) err = OTHER_WHEEL;
                    if (err) break;
                    sum_l = sum_r = 0; window_start = NOW;
                }
                BOX->elapsed_ms = (NOW - start) / MS;
                while (NOW - period < MS) {}
            }
            drive(ALL << 16); BOX->output = 0;
            if (err) break;
            BOX->elapsed_ms = duration / MS;
            if (cmd == SEQUENCE && s < 5) {
                panel_label(PAUSE); BOX->stage = PAUSE;
                err = settle(2000 * MS, token, &last, &seen);
            }
        }
    }
    drive(ALL << 16); BOX->output = 0; BOX->response = 0;
    BOX->error = err; BOX->stage = err ? ABORTED : COMPLETE;
    panel_label(BOX->stage);
    BOX->done = 1;
    FINISH(); /* Another run requires a new debugger entry and challenge. */
}
