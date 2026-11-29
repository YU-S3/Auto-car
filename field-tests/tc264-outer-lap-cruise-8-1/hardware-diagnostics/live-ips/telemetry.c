/* Wheel, battery and IMU sampling shared by the RAM and power-on diagnostics. */
typedef unsigned int u32;
typedef int i32;
#define REG(a) (*(volatile u32 *)(a))
#define NOW REG(0xf0000010u)
#ifndef DEBUG_IPS
#define DEBUG_IPS 1
#endif
#ifdef POWER_ON_MONITOR
#define MS (*(const u32 *)0x7000d084u)
#else
#define MS 100000u
#endif
#define INLINE static inline __attribute__((always_inline))
#include "../dual-wheel-sequence/ips.h"
#if DEBUG_IPS
#ifdef ROUTE_TRIAL
#include "route_layout.inc"
#else
#include "layout.inc"
#endif
#endif

#define IMU_OMR REG(0xf003c004u)
#define IMU_IN REG(0xf003c024u)
enum { SCLK=1u<<11, MISO=1u<<12, SELECT=1u<<13, MOSI=1u<<14 };
#define BUFFER ((unsigned char *)0x7000d100u)
#define NA ((i32)0x80000000u)
struct monitor {
    u32 magic, seq, stop, frames, page, elapsed_ms, valid, adc, imu_status;
    i32 battery_cv, left_count, right_count, left_rpm10, right_rpm10, mean_rps100;
    i32 accel_mg[3], gyro_cdps[3];
    u32 pins_l, pins_r, max_gap_us, motor_pads, fan_pad, stopped, interval_ms;
};
#define LIVE ((volatile struct monitor *)0x7000d000u)
struct enc {
    u32 previous, left, right, total_l, total_r, gap;
};
static void poll_wheels(struct enc *e) {
    u32 now=NOW, dt=now-e->previous;
    if (dt<MS) return;
    u32 l=REG(0xf0002e3cu)&65535u, r=REG(0xf0002e44u)&65535u;
    e->total_l -= (i32)((l-e->left+32768u)&65535u)-32768;
    e->total_r += (i32)((r-e->right+32768u)&65535u)-32768;
    e->left=l; e->right=r; e->previous=now;
    if (dt>e->gap) e->gap=dt;
}
#ifdef POWER_ON_MONITOR
/* Mode 0. Hold CS and MOSI on both sides of the active edge, including
 * the first and final bit. One implementation for configure and sample. */
static __attribute__((noinline)) u32 imu_byte(u32 value) {
    u32 incoming=0;
    for(u32 mask=128;mask;mask>>=1){
        IMU_OMR=(value&mask)?MOSI:MOSI<<16;
        delay_ticks(45);IMU_OMR=SCLK;delay_ticks(45);
        incoming=(incoming<<1)|!!(IMU_IN&MISO);
        IMU_OMR=SCLK<<16;
    }
    return incoming;
}
static __attribute__((noinline)) void sensor_transfer(u32 command, u32 value, unsigned char *dst, u32 size) {
    IMU_OMR=(SCLK|MOSI)<<16;delay_ticks(60);
    IMU_OMR=SELECT<<16;delay_ticks(60);
    imu_byte(command);
    if(dst)for(u32 i=0;i<size;++i)dst[i]=(unsigned char)imu_byte(0);
    else imu_byte(value);
    delay_ticks(60);IMU_OMR=SELECT;delay_ticks(60);
}
static __attribute__((noinline)) u32 sensor_register(u32 addr) {
    unsigned char v;
    sensor_transfer(0x80u|addr,0,&v,1);
    return v;
}
static __attribute__((noinline)) u32 configure_imu(void) {
    u32 identity=sensor_register(0x0f);
    REG(0x7000d08cu)=identity;
    if(identity!=0x6b)return 0;
    if(sensor_register(0x12)!=0x44 || sensor_register(0x10)!=0x40 || sensor_register(0x11)!=0x40){
        sensor_transfer(0x12,0x44,(void*)0,0);
        sensor_transfer(0x10,0x40,(void*)0,0);
        sensor_transfer(0x11,0x40,(void*)0,0);
    }
    return sensor_register(0x12)==0x44 && sensor_register(0x10)==0x40 && sensor_register(0x11)==0x40;
}
INLINE void imu_block(u32 address, unsigned char *dst, u32 n) {
    sensor_transfer(0x80u|address,0,dst,n);
}
#else
INLINE void imu_block(u32 address, unsigned char *dst, u32 n) {
    IMU_OMR=(SCLK|MOSI)<<16; IMU_OMR=SELECT<<16;
    for(u32 index=0;index<=n;++index) {
        u32 outgoing=index ? 0 : (address|0x80);
        u32 incoming=0;
        for(u32 mask=128;mask;mask>>=1) {
            IMU_OMR=(outgoing&mask)?MOSI:MOSI<<16;
            delay_ticks(25); IMU_OMR=SCLK; delay_ticks(25);
            incoming=(incoming<<1)|!!(IMU_IN&MISO);
            IMU_OMR=SCLK<<16;
        }
        if(index) dst[index-1]=(unsigned char)incoming;
    }
    IMU_OMR=SELECT;
}
#endif
#ifdef ROUTE_TRIAL
#include "../route/drive.h"
#endif
enum { V, L_RPM, R_RPM, L_COUNT, R_COUNT, MEAN, AX, AY, AZ, GX, GY, GZ, LP, RP };
#if DEBUG_IPS
struct field { unsigned char right, top, width, decimals, source, pad; };
static const struct field fields[]={
    {218,2,5,2,V,0}, {156,42,7,1,L_RPM,0},{234,42,7,1,R_RPM,0},
    {156,60,8,0,L_COUNT,0},{234,60,8,0,R_COUNT,0},{204,101,7,2,MEAN,0},
    {218,2,5,2,V,0},{128,41,7,3,AX,0},{234,41,8,2,GX,0},
    {128,60,7,3,AY,0},{234,60,8,2,GY,0},{128,79,7,3,AZ,0},{234,79,8,2,GZ,0},
    {151,102,2,0,LP,2},{222,102,2,0,RP,2}
};
INLINE void number(struct field f, i32 value) {
    unsigned char digits[12]; u32 len=0;
    if(value==NA){digits[len++]=10;digits[len++]=10;}
    else {
        u32 u=value<0?0u-(u32)value:(u32)value;
        do {
            if(f.decimals && len==f.decimals)digits[len++]=11;
            digits[len++]=u%10;u/=10;
        } while(u || len<=f.decimals || len<f.pad);
        if(value<0)digits[len++]=10;
        if(len>f.width){len=1;digits[0]=13;}
    }
    for(u32 d=0;d<len;++d){
        u32 left=f.right-9*(d+1);
        for(u32 y=0;y<16;++y){
            u32 bits=(glyph[digits[d]][2*y]<<8)|glyph[digits[d]][2*y+1];
            for(u32 x=0;x<9;++x) if(bits&(0x8000u>>x))
                BUFFER[(f.top+y)*30+((left+x)>>3)] |= 128u>>((left+x)&7);
        }
    }
}
#endif
INLINE i32 scaled(i32 value, i32 numerator, i32 denominator) {
    i32 n=value*numerator;
    return (n+(n<0?-denominator/2:denominator/2))/denominator;
}
__attribute__((used,noreturn,section(".entry"))) void telemetry(void) {
    __asm__ volatile("disable" ::: "memory");
    LIVE->magic=0;LIVE->seq=0;LIVE->stop=0;LIVE->stopped=0;LIVE->frames=0;
#if DEBUG_IPS
#ifdef ROUTE_TRIAL
    delay_ticks(700*MS);
    unsigned panel_settled=0;
#endif
    panel_start();
#endif
#ifdef POWER_ON_MONITOR
    REG(0x7000d088u)=configure_imu();
    REG(0x7000d090u)=0; /* subsequent IMU reconfiguration attempts */
    u32 last_good_imu=NOW;
#endif
    struct enc enc={NOW,REG(0xf0002e3cu)&65535u,REG(0xf0002e44u)&65535u,0,0,0};
#ifdef ROUTE_TRIAL
    TRACK->magic=0x52544540u;
    DRIVE->wheel[0].position=enc.left;DRIVE->wheel[1].position=enc.right;
    if(!pwm_setup())trip(&TRACK->state,MOTOR_CLOCK);
    TRACK->last_tick=NOW-75*MS;
#endif
    u32 prev=NOW,prev_l=0,prev_r=0,page=0,page_start=NOW,uptime=0;
    for(;;){
        u32 adc_sum=0,adc_n=0,adc_time=NOW-10*MS;
        do {
            poll_wheels(&enc);
#ifdef ROUTE_TRIAL
            if(panel_settled)route_service(&enc);
#endif
            if(NOW-adc_time>=10*MS){
                adc_time=NOW;u32 raw=REG(0xf00207acu);
                if((raw&0x81f00000u)==0x80b00000u){adc_sum+=raw&4095u;++adc_n;}
            }
        } while(NOW-prev<250*MS && !LIVE->stop);
        if(LIVE->stop) break;
        poll_wheels(&enc);
        u32 now=NOW,dt=(now-prev)/MS;prev=now;uptime+=dt;
        if(now-page_start>=6000*MS){page^=1;page_start=now;}
        i32 vals[14];
        i32 dl=(i32)(enc.total_l-prev_l), dr=(i32)(enc.total_r-prev_r);
        prev_l=enc.total_l;prev_r=enc.total_r;
        u32 valid=0,adc=adc_n?(adc_sum+adc_n/2)/adc_n:0;
        vals[V]=adc_n?(i32)((adc*3630u+2047u)/4095u):NA;
        if(adc_n)valid|=1;
        vals[L_COUNT]=(i32)enc.total_l;vals[R_COUNT]=(i32)enc.total_r;
        if(dt>=200 && dt<=2500 && enc.gap<100*MS && dl<400000 && dl>-400000 && dr<400000 && dr>-400000){
            vals[L_RPM]=scaled(dl*1000/(i32)dt,600,4002);
            vals[R_RPM]=scaled(dr*1000/(i32)dt,600,4209);
            vals[MEAN]=scaled(vals[L_RPM]+vals[R_RPM],1,12);valid|=2;
        }else{vals[L_RPM]=vals[R_RPM]=vals[MEAN]=NA;}
        u32 a=REG(0xf003a224u)>>8&1, b=REG(0xf003a024u)>>9&1, r=REG(0xf003c024u);
        vals[LP]=10*a+b;vals[RP]=10*((r>>3)&1)+(r&1);
#ifdef ROUTE_TRIAL
        unsigned status=0;
        if(DRIVE->imu_seq && NOW-DRIVE->imu_tick<220*MS){
            status=3;valid|=4;last_good_imu=now;
            for(unsigned i=0;i<3;i++){vals[AX+i]=DRIVE->accel[i];vals[GX+i]=DRIVE->gyro[i];}
        }else{
            for(unsigned i=AX;i<=GZ;++i)vals[i]=NA;
            if(now-last_good_imu>=1000*MS){REG(0x7000d088u)=configure_imu();last_good_imu=now;}
        }
#else
        unsigned char status=0,raw[12];
#ifdef POWER_ON_MONITOR
        if(now-last_good_imu>=1000u*MS) {
            REG(0x7000d088u)=configure_imu();
            ++REG(0x7000d090u);
            last_good_imu=now;
        }
        if(REG(0x7000d088u)==1)
#endif
            imu_block(0x1e,&status,1);
        if(status!=0xff && (status&3)==3){
#ifdef POWER_ON_MONITOR
            last_good_imu=now;
#endif
            imu_block(0x22,raw,12); valid|=4;
            for(u32 i=0;i<3;++i){
                i32 g=(short)(raw[i*2]|(raw[i*2+1]<<8));
                i32 acc=(short)(raw[6+i*2]|(raw[7+i*2]<<8));
                vals[AX+i]=scaled(acc,61,1000); vals[GX+i]=scaled(g,875,1000);
            }
        }else for(u32 i=AX;i<=GZ;++i)vals[i]=NA;
#endif
#if DEBUG_IPS
#ifdef ROUTE_TRIAL
        unsigned redraw=0;
        if(!panel_settled && uptime>=1600){
            panel_start();
            panel_settled=1;
            redraw=1;
        }
        draw_route(page);
#else
        for(u32 i=0;i<4050;++i)BUFFER[i]=page_bits[page][i];
#endif
        for(u32 i=page?6:0;i<(page?15:6);++i)number(fields[i],vals[fields[i].source]);
        PANEL_OMR=CS<<16;
#ifndef POWER_ON_MONITOR
        window(0,0,240,135);
#endif
        for(u32 y=0;y<135;++y){
            poll_wheels(&enc);
#ifdef ROUTE_TRIAL
            motion_tick();
            if(panel_settled && (y%12)==0)route_service(&enc);
#endif
#ifdef POWER_ON_MONITOR
            unsigned char *prior=(unsigned char *)0x7000b000u + y*30;
            const unsigned char *line=BUFFER+y*30;
            u32 changed=!LIVE->frames;
#ifdef ROUTE_TRIAL
            changed|=redraw;
#endif
            for(u32 i=0;i<30;++i) {
                changed|=prior[i]^line[i];
                prior[i]=line[i];
            }
            if(!changed)continue;
            window(0,y,240,1);
#endif
            u32 ink=y<21?0x6fffu:0xffffu;
            for(u32 x=0;x<30;++x){
                u32 bits=BUFFER[y*30+x];
                for(u32 m=128;m;m>>=1)word((bits&m)?ink:0x0841u);
            }
        }
        PANEL_OMR=CS;
#endif
        ++LIVE->seq; __asm__ volatile("dsync":::"memory");
        LIVE->page=page; LIVE->valid=valid; LIVE->adc=adc;LIVE->elapsed_ms=uptime;
        LIVE->imu_status=status;LIVE->battery_cv=vals[V];LIVE->left_count=vals[L_COUNT];LIVE->right_count=vals[R_COUNT];
        LIVE->left_rpm10=vals[L_RPM];LIVE->right_rpm10=vals[R_RPM];LIVE->mean_rps100=vals[MEAN];
        for(u32 i=0;i<3;++i){LIVE->accel_mg[i]=vals[AX+i];LIVE->gyro_cdps[i]=vals[GX+i];}
        LIVE->pins_l=vals[LP];LIVE->pins_r=vals[RP];LIVE->max_gap_us=enc.gap/(MS/1000u);
        LIVE->motor_pads=REG(0xf003b124u)&0x1e00;LIVE->fan_pad=(REG(0xf003c124u)>>2)&1;
        LIVE->interval_ms=dt;++LIVE->frames;LIVE->magic=0x49505332;enc.gap=0;
        __asm__ volatile("dsync":::"memory");++LIVE->seq;
    }

#ifdef ROUTE_TRIAL
    cut_power();
#endif
    IMU_OMR=SELECT;
#if DEBUG_IPS
    PANEL_OMR=CS;
#endif
    LIVE->stopped=1;
    for(;;){}
}
