/* The caller has exclusive use of the five IPS pins during this diagnostic. */
#define PANEL_OMR REG(0xf003b504u)
enum { DC = 1, RESET = 2, CS = 4, CLK = 8, DATA = 32 };
static const unsigned char labels[][512] = {
#include "labels.inc"
};

#ifdef POWER_ON_MONITOR
/* The cold-start bench uses reset pad settings. Keep data and D/C stable
 * before each rising clock edge, and return the clock to idle before changing D/C. */
static inline __attribute__((always_inline)) void panel_half_clock(void) {
    unsigned start=NOW;
    while(NOW-start<20u){}
}
static __attribute__((noinline)) void send_byte(unsigned v) {
    for (unsigned mask=128; mask; mask>>=1) {
        PANEL_OMR=(CLK<<16)|((v&mask)?DATA:(DATA<<16));
        panel_half_clock();
        PANEL_OMR=CLK;
        panel_half_clock();
        PANEL_OMR=CLK<<16;
    }
}
#else
INLINE void send_byte(unsigned v) {
    for (unsigned mask = 128; mask; mask >>= 1) {
        PANEL_OMR = (CLK << 16) | ((v & mask) ? DATA : (DATA << 16));
        PANEL_OMR = CLK;
    }
}
#endif
#ifdef ROUTE_TRIAL
#define PANEL_HELPER static __attribute__((noinline))
#else
#define PANEL_HELPER INLINE
#endif
PANEL_HELPER void command(unsigned value) {
    PANEL_OMR = DC << 16;
    send_byte(value);
    PANEL_OMR = DC;
}
PANEL_HELPER void word(unsigned value) {
    send_byte(value >> 8);
    send_byte(value);
}
PANEL_HELPER void window(unsigned x, unsigned y, unsigned width, unsigned height) {
    command(0x2a); word(x + 40); word(x + width + 39);
    command(0x2b); word(y + 52); word(y + height + 51);
    command(0x2c);
}
INLINE void delay_ticks(unsigned duration) {
    unsigned start = NOW;
    while (NOW - start < duration) {}
}
PANEL_HELPER void panel_start(void) {
    static const unsigned char setup[] = {
        0x36,1,0xa0, 0x3a,1,5, 0xb2,5,12,12,0,0x33,0x33,
        0xb7,1,0x35, 0xbb,1,0x37, 0xc0,1,0x2c, 0xc2,1,1,
        0xc3,1,0x12, 0xc4,1,0x20, 0xc6,1,0x0f, 0xd0,2,0xa4,0xa1,
        0xe0,14,0xd0,4,13,17,19,0x2b,0x3f,0x54,0x4c,0x18,13,11,0x1f,0x23,
        0xe1,14,0xd0,4,12,17,19,0x2c,0x3f,0x44,0x51,0x2f,0x1f,0x1f,0x20,0x23,
        0x21,0,0x29,0
    };
    PANEL_OMR = CS | ((CLK | DC | RESET | DATA) << 16);
    REG(0xf003b510u) = (REG(0xf003b510u) & 0x07070707u) | 0x80808080u;
    REG(0xf003b514u) = (REG(0xf003b514u) & ~0xf800u) | 0x8000u;
#ifdef POWER_ON_MONITOR
    delay_ticks(80 * MS);
#else
    delay_ticks(8 * MS);
#endif
    PANEL_OMR = RESET; delay_ticks(130 * MS);
    PANEL_OMR = CS << 16; command(0x11); delay_ticks(130 * MS);
    for (unsigned i = 0; i < sizeof setup;) {
        command(setup[i++]);
        unsigned count = setup[i++];
        while (count--) send_byte(setup[i++]);
    }
#ifdef POWER_ON_MONITOR
    PANEL_OMR=CS|(CLK<<16); /* The first telemetry frame overwrites every pixel. */
#else
    window(0, 0, 240, 135);
    for (unsigned i = 0; i < 240u * 135u; ++i) word(0);
#endif
}
INLINE void panel_label(unsigned index) {
    window(56, 51, 128, 32);
    for (unsigned i = 0; i < 512; ++i) {
        unsigned bits = labels[index][i];
        for (unsigned m = 128; m; m >>= 1) word((bits & m) ? 0xffff : 0);
    }
}
