/* RAM recovery for this board's dedicated PF1 S7 only. The host must hold a
   successful pre-allocation blank check and verify the whole payload. Command
   sequences follow the TC26B IfxFlash routines. No application sector erase. */
typedef unsigned int Word;
#define R(a) (*(volatile Word *)(a))
#define FSR R(0xf8002010u)
#define STM R(0xf0000010u)
#define STATUS ((volatile Word *)0x7000c800u)
#define BLOCK ((const volatile Word *)0x70006000u)
#define BASE 0xa011c000u
#define SYNC() __asm__ volatile("dsync":::"memory")
#define INLINE static inline __attribute__((always_inline))
INLINE void endinit(Word on){
    const Word a=0xf00360f0u;Word old=R(a),key=(old^0xfcu)&~3u;
    if(old&2u)R(a)=key|1u;
    R(a)=key|2u|on;
    while((R(a)&1u)!=on){}
}
INLINE void flash_command(Word a,Word n,Word opcode,Word trigger){
    endinit(0);
    R(0xaf00aa50u)=a;R(0xaf00aa58u)=n;R(0xaf00aaa8u)=opcode;R(0xaf00aaa8u)=trigger;
    SYNC();endinit(1);
}
INLINE int ready(Word flag){
    Word start=STM;
    do{
        Word s=FSR;STATUS[2]=s;
        if(s&0x067ff800u)return 0;
        if((s&flag) && !(s&0x1fu))return 1;
    }while(STM-start<100000000u);
    return 0;
}
__attribute__((section(".entry"),used,noreturn)) void module_writer(void){
    __asm__ volatile("disable":::"memory");
    Word n=STATUS[3];STATUS[0]=1;
    if(n<32 || n>16384 || n%32 || (R(0xf00360f0u)&3)!=3 ||
        (R(0xf8002024u)|R(0xf800203cu))&(1u<<7))goto done;
    STATUS[0]=2;
    flash_command(BASE,1,0x80,0x50);
    if(!ready(0x100))goto done;
    R(0xaf005554u)=0xfa;SYNC();
    STATUS[0]=3;
    flash_command(BASE,1,0x80,0x5f);
    if(!ready(0x100))goto done;
    R(0xaf005554u)=0xfa;SYNC();
    for(Word i=0;i<n;i+=32){
        STATUS[0]=4;STATUS[1]=i;
        R(0xaf005554u)=0x50;SYNC();
        if(!ready(0x200))goto done;
        for(Word j=0;j<8;j+=2){
            R(0xaf0055f0u)=BLOCK[i/4+j];
            R(0xaf0055f4u)=BLOCK[i/4+j+1];SYNC();
        }
        STATUS[0]=5;
        flash_command(BASE+i,0,0xa0,0xaa);
        if(!ready(0x80))goto done;
        R(0xaf005554u)=0xfa;SYNC();
    }
    STATUS[0]=6;
done:
    STATUS[4]=0x454e4431u;SYNC();
    for(;;)__asm__ volatile("nop");
}

