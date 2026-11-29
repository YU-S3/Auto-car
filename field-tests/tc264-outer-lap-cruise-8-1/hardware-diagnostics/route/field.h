/* Complete VSYNC interval. Each of 120 rows ends in the sensor's blanking bytes. */
static int unpack_pixels(const volatile Pixel *p,const volatile Pixel *end,Pixel *out){
    int nominal=(int)(end-p+60)/120;
    if(nominal<64 || nominal>192)return 0;
    for(int row=119;row>=0;row--){
        if((row&7)==0)SERVICE_WHEELS();
        int best=0,cost=999;
        for(int n=nominal-6;n<=nominal+4;n++){
            if(end-p>n && !p[n] && p[n-1]){
                int d=magnitude_i(n+1-nominal);
                if(d<cost){best=n;cost=d;}
            }
        }
        /* Some complete fields contain a single stretched row. Use a more
           distant blank only if there is exactly one plausible delimiter;
           the entire interval must still decode to exactly 120 rows. */
        if(!best){
            for(int n=nominal+5;n<=nominal+8 && n<end-p;n++){
                if(!p[n] && p[n-1]){
                    if(best)return 0;
                    best=n;
                }
            }
        }
        if(!best)return 0;
        for(int x=0;x<WIDTH;x++)out[row*WIDTH+WIDTH-1-x]=p[(x*best+best/2)/WIDTH];
        p+=best;while(p<end && !*p)p++;
    }
    return p==end;
}
