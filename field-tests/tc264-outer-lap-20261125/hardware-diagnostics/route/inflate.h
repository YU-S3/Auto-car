/* Startup decoder for raw DEFLATE stored/fixed blocks (RFC 1951).
   The builder bounds the input and compares a full host decode with the ELF. */
#ifdef ROUTE_INFLATE_HOST
#define BOOT
#else
#define BOOT __attribute__((section(".cold_setup")))
#endif
/* Encode the low 16 bits of halfword-aligned CALL/J displacements relative
   to the start of PSPR. The encoder applies the exact inverse scan.
   Inspect only opcode bytes and leave all constants outside this stream. */
static BOOT void restore_branches(unsigned char *code,unsigned size){
    for(unsigned i=0;i+3<size;i+=2){
        if(code[i]!=0x6d && code[i]!=0x1d)continue;
        unsigned addr=((unsigned)code[i+3]<<8) | code[i+2];
        addr-=i/2;
        code[i+2]=(unsigned char)addr;
        code[i+3]=(unsigned char)(addr>>8);i+=2;
    }
}
struct bit_input { const unsigned char *p,*end; unsigned bits,count; };
static BOOT unsigned get_bits(struct bit_input *s,unsigned n){
    while(s->count<n){
        if(s->p==s->end)return 65535;
        s->bits|=(unsigned)*s->p++<<s->count;s->count+=8;
    }
    unsigned value=s->bits&((1u<<n)-1);
    s->count-=n;s->bits>>=n;return value;
}
static BOOT unsigned code_bits(struct bit_input *s,unsigned n){
    unsigned v=0;
    while(n--)v=(v<<1)|get_bits(s,1);
    return v;
}
static BOOT int inflate_fixed(const unsigned char *in,unsigned size,unsigned char *out,unsigned len){
    struct bit_input s={in,in+size,0,0};
    unsigned pos=0,last;
    do{
        last=get_bits(&s,1);
        unsigned type=get_bits(&s,2);
        if(type==0){
            s.bits=s.count=0;
            unsigned n=get_bits(&s,16);
            if(get_bits(&s,16)!=(n^65535u) || n>len-pos || (unsigned)(s.end-s.p)<n)return 0;
            while(n--)out[pos++]=*s.p++;
            continue;
        }
        if(type!=1)return 0;
        for(;;){
            unsigned c=code_bits(&s,7),sym;
            if(c<24)sym=256+c;
            else{
                c=c*2+get_bits(&s,1);
                if(c<192)sym=c-48;
                else if(c<200)sym=280+c-192;
                else sym=c*2+get_bits(&s,1)-400+144;
            }
            if(sym<256){if(pos==len)return 0;out[pos++]=(unsigned char)sym;continue;}
            if(sym==256)break;
            if(sym>285)return 0;
            unsigned k=sym-257,n;
            if(k<8)n=k+3;
            else if(k==28)n=258;
            else{unsigned e=(k>>2)-1;n=((4+(k&3))<<e)+3+get_bits(&s,e);}
            unsigned d=code_bits(&s,5);
            if(d>29)return 0;
            unsigned back=d+1;
            if(d>=4){unsigned e=(d>>1)-1;back=((2+(d&1))<<e)+1+get_bits(&s,e);}
            if(!back || back>pos || n>len-pos)return 0;
            while(n--){out[pos]=out[pos-back];pos++;}
        }
    }while(!last);
    return pos==len;
}
