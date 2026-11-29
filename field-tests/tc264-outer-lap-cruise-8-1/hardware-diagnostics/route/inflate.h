/* Startup decoder for raw DEFLATE blocks (RFC 1951).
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
struct tree {
    unsigned short count[16],symbol[288];
};
static BOOT int make_tree(struct tree *tree,const unsigned char *lengths,unsigned n){
    unsigned short offset[16];
    /* Startup cannot call a RAM-resident memset before unpacking it. */
    volatile unsigned short *count=tree->count;
    for(unsigned i=0;i<16;i++)count[i]=0;
    for(unsigned i=0;i<n;i++)count[lengths[i]]++;
    int space=1;
    unsigned start=0;
    for(unsigned i=1;i<16;i++){
        space=2*space-count[i];if(space<0)return 0;
        offset[i]=start;start+=count[i];
    }
    for(unsigned i=0;i<n;i++)if(lengths[i])tree->symbol[offset[lengths[i]]++]=i;
    return 1;
}
static BOOT unsigned symbol(struct bit_input *s,const struct tree *tree){
    unsigned base=0,code=0;
    for(unsigned i=1;i<=15;i++){
        unsigned bit=get_bits(s,1);if(bit>1)return 65535;
        code=2*code+bit;
        unsigned count=tree->count[i];
        if(code<count)return tree->symbol[base+code];
        code-=count;base+=count;
    }
    return 65535;
}
static BOOT int dynamic_trees(struct bit_input *s,struct tree *lit,struct tree *dist){
    unsigned nl=get_bits(s,5)+257,nd=get_bits(s,5)+1,nc=get_bits(s,4)+4;
    if(nl>286 || nd>32 || nc>19)return 0;
    unsigned char lengths[318];
    volatile unsigned char *values=lengths;
    for(unsigned i=0;i<19;i++)values[i]=0;
    for(unsigned i=0;i<nc;i++){
        /* RFC 1951 order: 16,17,18,0,8,7,9,6,...,1,15.
           Computing the index avoids a lookup from RAM before it is populated. */
        unsigned index=i<3?16+i:i==3?0:(i&1)?(19-i)/2:(12+i)/2;
        unsigned b=get_bits(s,3);if(b>7)return 0;
        lengths[index]=b;
    }
    if(!make_tree(lit,lengths,19))return 0;
    for(unsigned i=0;i<nl+nd;){
        unsigned value=symbol(s,lit),run=1;
        if(value>=16){
            if(value>18 || (value==16 && !i))return 0;
            run=value==18?11+get_bits(s,7):3+get_bits(s,value==16?2:3);
            value=value==16?lengths[i-1]:0;
        }
        if(run>nl+nd-i)return 0;
        while(run--)lengths[i++]=value;
    }
    return lengths[256] && make_tree(lit,lengths,nl) && make_tree(dist,lengths+nl,nd);
}
static BOOT int inflate_route(const unsigned char *in,unsigned size,unsigned char *out,unsigned len){
    struct bit_input s={in,in+size,0,0};
    struct tree lit,dist;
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
        if(type!=1 && (type!=2 || !dynamic_trees(&s,&lit,&dist)))return 0;
        for(;;){
            unsigned sym;
            if(type==2)sym=symbol(&s,&lit);
            else{
                unsigned c=code_bits(&s,7);
                if(c<24)sym=256+c;
                else{
                    c=c*2+get_bits(&s,1);
                    if(c<192)sym=c-48;
                    else if(c<200)sym=280+c-192;
                    else sym=c*2+get_bits(&s,1)-400+144;
                }
            }
            if(sym<256){if(pos==len)return 0;out[pos++]=(unsigned char)sym;continue;}
            if(sym==256)break;
            if(sym>285)return 0;
            unsigned k=sym-257,n;
            if(k<8)n=k+3;
            else if(k==28)n=258;
            else{unsigned e=(k>>2)-1;n=((4+(k&3))<<e)+3+get_bits(&s,e);}
            unsigned d=type==2?symbol(&s,&dist):code_bits(&s,5);
            if(d>29)return 0;
            unsigned back=d+1;
            if(d>=4){unsigned e=(d>>1)-1;back=((2+(d&1))<<e)+1+get_bits(&s,e);}
            if(!back || back>pos || n>len-pos)return 0;
            while(n--){out[pos]=out[pos-back];pos++;}
        }
    }while(!last);
    return pos==len;
}
