/* MT9V034 SCCB and TC26x ERU/DMA. The hardware PWM runs during capture. */
#define RAW_BASE 0x60004000u
#define DESC_BASE 0x60010000u
#define MARKS 0x60010100u
#define CAP_BYTES 48000u
#define FRAME ((Pixel *)0x70003000u)
/* CPU1 is parked. This buffer is beyond channel descriptors/VSYNC marks,
   within the 120 KiB CPU1 DSPR; keep the logged primary field intact. */
#define NEXT_FRAME ((Pixel *)0x60011000u)
#define DCH(n) (0xf0012000u+32u*(n))
#define TSR(n) REG(0xf0011e00u+4u*(n))
#define SRC_V REG(0xf0038cd4u)
#define SRC_P REG(0xf0038cd8u)
static void cam_pin(unsigned port,unsigned bit,int high){
    REG(port+4)=high?(1u<<bit):(1u<<(16+bit));
    delay_ticks(MS/200); /* 5 us with the boot clock */
}
#define SDA(v) cam_pin(0xf003d200u,4,(v))
#define SCL(v) cam_pin(0xf003d300u,13,(v))
static void cam_start(void){SDA(1);SCL(1);SDA(0);SCL(0);}
static void cam_stop(void){SDA(0);SCL(1);SDA(1);}
static int cam_send(unsigned byte){
    for(unsigned bit=128;bit;bit>>=1){SDA(byte&bit);SCL(1);SCL(0);}
    SDA(1);SCL(1);int ack=!(REG(0xf003d224u)&16);SCL(0);return ack;
}
static int cam_read_byte(int ack){
    unsigned data=0;SDA(1);
    for(int i=0;i<8;i++){SCL(1);data=data*2+!!(REG(0xf003d224u)&16);SCL(0);}
    SDA(!ack);SCL(1);SCL(0);SDA(1);return data;
}
static int cam_get(unsigned index){
    cam_start();int ok=cam_send(0xb8) && cam_send(index);cam_start();ok=ok && cam_send(0xb9);
    int hi=cam_read_byte(1),lo=cam_read_byte(0);cam_stop();return ok?(hi<<8)|lo:-1;
}
static int camera_init(void){
    REG(0xf003d304)=1<<13;REG(0xf003d204)=1<<4;
    REG(0xf003d31c)=(REG(0xf003d31c)&~0xf800u)|0xc000u;
    REG(0xf003d214)=(REG(0xf003d214)&~0xf8u)|0xc0u;
    if(cam_get(0)!=0x1324 || cam_get(3)!=480 || cam_get(4)!=752)return 0;
    int mode=cam_get(13);if(mode!=0x300 && mode!=0x30a)return 0;
    cam_start();int ok=cam_send(0xb8)&&cam_send(13)&&cam_send(3)&&cam_send(10);cam_stop();
    if(!ok || cam_get(13)!=0x30a)return 0;
    /* ECC locations receive double-word writes before DMA byte accesses. */
    volatile unsigned long long *mem=(volatile unsigned long long *)RAW_BASE;
    for(unsigned i=0;i<(MARKS+64-RAW_BASE)/8;i++)mem[i]=0;
    mem=(volatile unsigned long long *)FRAME;
    for(unsigned i=0;i<(WIDTH*HEIGHT)/8;i++)mem[i]=0;
    mem=(volatile unsigned long long *)NEXT_FRAME;
    for(unsigned i=0;i<(WIDTH*HEIGHT)/8;i++)mem[i]=0;
    return 1;
}
static int reset_channel(unsigned n){
    TSR(n)=1|(1<<18);unsigned start=NOW;
    while(TSR(n)&1){if(NOW-start>MS*3)return 0;}
    REG(DCH(n)+28)=(1<<26)|(1<<25);return 1;
}
static void dma_desc(unsigned adr,unsigned src,unsigned dst,unsigned ad,unsigned cfg,unsigned next){
    REG(adr)=0;REG(adr+4)=0;REG(adr+8)=src;REG(adr+12)=dst;REG(adr+16)=ad;REG(adr+20)=cfg;REG(adr+24)=next;
}
#include "field.h"
static int read_field(int i,Pixel *out){
    unsigned a=REG(MARKS+4*i),z=REG(MARKS+4*i+4);
    return a>RAW_BASE && z>a && z<RAW_BASE+CAP_BYTES &&
           unpack_pixels((const volatile Pixel*)a,(const volatile Pixel*)z,out);
}
static int camera_frame(int *next_field){
    if(!reset_channel(4)||!reset_channel(5))return -2;
    for(int i=0;i<3;i++){
        unsigned addr=DESC_BASE+i*32;
        dma_desc(addr,0xf003a024,RAW_BASE+i*16000,(1<<20)|0x88|(i<2?(12<<16):0),
                 (2u<<30)|16000|(i<2?(1<<20):0),i<2?addr+32:0);
        REG(addr+28)=0;
    }
    for(int i=0;i<16;i++)REG(MARKS+i*4)=0;
    for(int j=0;j<28;j+=4){
        unsigned value=REG(DESC_BASE+j);
        if(REG(DCH(5)+j)!=value)REG(DCH(5)+j)=value;
    }
    /* Channel 4 has no shadow mode. A CPU store even of zero to SHADR4
       signalled a data-access trap on this TC26x. Only program its active fields. */
    REG(DCH(4)+8)=DCH(5)+12;REG(DCH(4)+12)=MARKS;
    REG(DCH(4)+16)=(1<<20)|0x88;REG(DCH(4)+20)=(2u<<30)|(2<<21)|16;
    REG(0xf0036224)=0x12<<16;
    REG(0xf0036210)=(1<<24)|(1<<27)|(1<<28);REG(0xf0036218)=(1<<9)|(1<<10)|(1<<11);
    REG(0xf003622c)=(1<<14)|(2u<<30)|(1<<20);
    SRC_V=0x1c04|(1<<25)|(1<<28);SRC_P=0x1c05|(1<<25)|(1<<28);
    TSR(4)=1<<16;TSR(5)=1<<16;
    unsigned start=NOW;
    while(NOW-start<MS*100 && !REG(MARKS+12)){motion_tick();delay_ticks(MS/2);}
    SRC_V=0;SRC_P=0;REG(0xf0036210)=0;REG(0xf0036218)=0;REG(0xf003622c)=0;
    TSR(4)=1<<17;TSR(5)=1<<17;delay_ticks(MS/10);
    /* Prefer a recent complete pair. A single complete interval is still
       usable for normal tracking. Preserve separate failure evidence. */
    int last=-1;
    for(int i=0;i<4;i++){
        unsigned a=REG(MARKS+4*i),z=REG(MARKS+4*i+4);
        if(a>RAW_BASE && z>a && z<RAW_BASE+CAP_BYTES)last=i;
    }
    if(last<0)return -3;
    for(int i=last-1;i>=0;i--){
        if(read_field(i,FRAME)){*next_field=i+1;return 1;}
    }
    if(read_field(last,FRAME)){*next_field=4;return 1;}
    return -4;
}
