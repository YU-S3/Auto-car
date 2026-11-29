/* Dedicated TC264D bench monitor. No PWM peripheral or CPU1 is started. */
typedef unsigned int u32;
#define R(a) (*(volatile u32 *)(a))
#define INLINE static inline __attribute__((always_inline))
#define GPT 0xf0002e00u
#define VADC 0xf0020000u
#define P20 0xf003c000u
#define TICKS R(0x7000d084u)
#define STAGE R(0x7000d080u)
#define CLOCK_IN (1u<<11)
#define CS (1u<<13)
#define MOSI (1u<<14)
extern const unsigned char monitor_traps[];

INLINE void set_endinit(u32 con, u32 enabled) {
    u32 old=R(con);
    u32 password_and_reload=(old ^ 0xfcu)&~3u;
    if(old&2u)R(con)=password_and_reload|1u;
    R(con)=password_and_reload|2u|enabled;
    while((R(con)&1u)!=enabled){}
}
INLINE void set_mode(u32 addr,u32 mask,u32 value) {
    R(addr)=(R(addr)&~mask)|(value&mask);
}
INLINE void wait_ticks(u32 ticks) {
    u32 start=R(0xf0000010u);
    while(R(0xf0000010u)-start<ticks){}
}
INLINE void stopped(u32 why) {
    STAGE=0xe0000000u|why;
    for(;;){}
}
#ifdef ROUTE_TRIAL
#include "../route/inflate.h"
extern const unsigned char __stream[],__const_size[];
extern unsigned long long __payload_start[],__payload_end[];
__attribute__((used,noreturn,section(".cold_setup"))) void route_unpack(void){
    unsigned code=(u32)__payload_end-(u32)__payload_start, constants=(u32)__const_size;
    unsigned length=code+constants;
    volatile unsigned long long *tmp=(volatile unsigned long long *)0x70006000u;
    unsigned char *out=(unsigned char*)tmp;
    for(unsigned i=0;i<length/8;i++)tmp[i]=0;
    unsigned size=__stream[0]|__stream[1]<<8;
    if(size>0xa0004000u-(u32)__stream-2 || !inflate_route(__stream+2,size,out,length))for(;;){}
    restore_branches(out+constants,code);
    volatile unsigned long long *tables=(volatile unsigned long long *)0x70001000u;
    for(unsigned i=0;i<constants/8;i++)tables[i]=tmp[i];
    for(unsigned i=0;i<code/8;i++)__payload_start[i]=tmp[constants/8+i];
    /* Peripheral setup is part of the verified PSPR payload. The Flash and
       PSPR addresses require an indirect jump after all copies are visible. */
    __asm__ volatile("dsync\n\tisync\n\tmovh.a %%a15,hi:cold_setup\n\tlea %%a15,[%%a15]lo:cold_setup\n\tji %%a15":::"a15","memory");
    __builtin_unreachable();
}
/* Entered by a jump from the reset vector, before the CSA and DSPR exist.
 * Keep this leaf free of calls and stack accesses; the route build audits it.
 * Both watchdogs start in ENDINIT timeout mode after reset on TC26x. */
__attribute__((used,noreturn,section(".cold_setup"))) void route_reset_guard(void) {
    R(0xf003b104u)=0x1e00u<<16;
    R(0xf003c104u)=4u<<16;
    set_endinit(0xf0036100u,0);R(0xf0036104u)|=8;set_endinit(0xf0036100u,1);
    set_endinit(0xf00360f0u,0);R(0xf00360f4u)|=8;set_endinit(0xf00360f0u,1);
    __asm__ volatile("j route_memory_init":::"memory");__builtin_unreachable();
}
#define PERIPHERAL_SETUP __attribute__((used,noreturn))
#else
#define PERIPHERAL_SETUP __attribute__((used,noreturn,section(".cold_setup")))
#endif
PERIPHERAL_SETUP void cold_setup(void) {
    const u32 cpu_wdt=0xf0036100u, safety_wdt=0xf00360f0u;
    /* Preload low before enabling GPIO outputs. */
    R(0xf003b104u)=0x1e00u<<16;
    R(0xf003c104u)=4u<<16;
    set_mode(0xf003b118u,0xf8f8f800,0x80808000);
    set_mode(0xf003b11cu,0xf8,0x80);
    set_mode(0xf003c110u,0xf80000,0x800000);
    STAGE=1;
    /* Bench software runs with both watchdogs disabled, ENDINIT is restored. */
    set_endinit(cpu_wdt,0);
#ifndef ROUTE_TRIAL
    R(cpu_wdt+4)|=8;
#endif
    __asm__ volatile("mtcr $btv,%0\n\tisync"::"d"((u32)monitor_traps):"memory");
#ifdef ROUTE_TRIAL
    extern const unsigned char route_irq_table[];
    __asm__ volatile("mtcr $biv,%0\n\tisync"::"d"((u32)route_irq_table):"memory");
#endif
    R(GPT)=0;R(VADC)=0;
#ifdef ROUTE_TRIAL
    R(0xf019fd00u)=0;
#endif
    set_endinit(cpu_wdt,1);
#ifndef ROUTE_TRIAL
    set_endinit(safety_wdt,0);R(safety_wdt+4)|=8;set_endinit(safety_wdt,1);
#endif
#ifndef ROUTE_TRIAL
    if((R(0xf003b124u)&0x1e00u)||(R(0xf003c124u)&4u))stopped(1);
#endif
    u32 ccu0=R(0xf0036030u),ccu1=R(0xf0036034u);
    u32 source_khz=100000u; /* Power-on backup clock, TC26x UM 4.1.2. */
    if(((ccu0>>28)&3)==1){
        u32 pll0=R(0xf0036018u),pll1=R(0xf003601cu);
        if((R(0xf0036014u)&13u)!=4u || ((ccu1>>28)&3)!=1u)stopped(2);
        source_khz=20000u*(((pll0>>9)&127)+1)/(((pll0>>24)&15)+1)/((pll1&127)+1);
    }else if((ccu0>>28)&3)stopped(2);
    u32 stm_div=(ccu1>>8)&15,spb_div=(ccu0>>16)&15;
    if(!stm_div||!spb_div)stopped(3);
    TICKS=source_khz/stm_div;
    if(TICKS<10000||TICKS>200000)stopped(4);
#ifdef ROUTE_TRIAL
    /* Allow the connector pads to settle after the cold power ramp. A mismatch
       locks out motion while still allowing the dashboard to indicate a fault. */
    wait_ticks(5*TICKS);
    R(0x7000d09cu)=(R(0xf003b124u)&0x1e00u)|(R(0xf003c124u)&4u);
#endif
    for(u32 tries=0;(R(GPT)|R(VADC))&2;++tries)if(tries==100000)stopped(5);
    STAGE=2;
    /* GPT12 count-on-rising-edge and direction input, identical to calibration. */
    set_mode(0xf003a218u,0xf8,0);set_mode(0xf003a018u,0xf800,0);
    set_mode(P20+0x10,0xf80000f8,0);
    R(GPT+4)&=~0x33c0u;
    R(GPT+0x3c)=32768;R(GPT+0x44)=32768;
    R(GPT+0x18)=0x1149;R(GPT+0x20)=0x149;
    /* AN11 -> G0 result 11. Request only the onboard battery channel. */
    u32 adc_div=(source_khz/spb_div+19999u)/20000u;
    if(!adc_div || adc_div>32)stopped(6);
    R(VADC+0x80)=0x8000u|(adc_div-1);
    R(VADC+0x480)=3;
    wait_ticks(2*TICKS);
    R(VADC+0x80)|=1u<<31;
    wait_ticks(5*TICKS);
    R(VADC+0x62c)=11u<<16;R(VADC+0x484)=0x04000100;
    R(VADC+0x180)=1u<<11;R(VADC+0x204)=0x211;
    STAGE=3;
    R(P20+4)=CS|((CLOCK_IN|MOSI)<<16);
    set_mode(P20+0x1c,0x00f8f8f8u,0x00808000u);
    set_mode(P20+0x18,0xf8000000u,0x80000000u);
    /* Device identification/configuration is shared with runtime recovery. */
    STAGE=0x49505346u;
    __asm__ volatile("movh.a %%a15,hi:telemetry\n\tlea %%a15,[%%a15]lo:telemetry\n\tji %%a15":::"a15","memory");
    __builtin_unreachable();
}
