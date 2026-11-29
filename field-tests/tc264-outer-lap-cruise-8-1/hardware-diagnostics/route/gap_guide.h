/* Search the full width for the near anchor, then a corridor projected from
   two near bands. Multiple candidates in the corridor are ambiguous. */
static int narrow_centre(const Pixel *row,int threshold,int predicted,int tolerance){
    int found=-1;
    for(int x=0;x<WIDTH;){
        if(row[x]<threshold){x++;continue;}
        int start=x++;
        while(x<WIDTH && row[x]>=threshold)x++;
        int width=x-start,centre=(start+x-1)/2;
        if(width<2 || width>13 || start<1 || x==WIDTH ||
           magnitude_i(centre-predicted)>tolerance)continue;
        if(found>=0)return -2;
        found=centre;
    }
    return found;
}

static int edge_recovery(const Pixel *im,int t,int previous_near,int previous_far,int *near_x,int *far_x,void (*service)(void)){
    int upper=0,lower=0,last=-1;
    for(int y=114;y>=82;y-=4){
        int x=narrow_centre(im+y*WIDTH,t,48,WIDTH);
        if(x<0 || (last>=0 && magnitude_i(x-last)>3))return 0;
        if(y>=102)lower+=x;
        if(y<=94)upper+=x;
        last=x;
    }
    lower=(lower+2)/4;upper=(upper+2)/4;
    int near=(lower+upper)/2;
    if(magnitude_i(near-48)<29 || magnitude_i(near-previous_near)>16 ||
       (near-48)*(previous_far-48)<=0)return 0;
    int gap=0,far=0,far_n=0,mid_n=0;
    for(int y=80;y>=16;y-=2){
        /* Mean anchor heights are 108 and 88. */
        if(service && !(y&15))service();
        int expected=upper+(y-88)*(lower-upper)/20;
        int x=narrow_centre(im+y*WIDTH,t,expected,6);
        if(x<0){if(++gap>6)return 0;continue;}
        gap=0;
        if(y>=40 && y<=66)mid_n++;
        if(y<=30){far+=x;far_n++;}
    }
    if(mid_n<8 || far_n<5)return 0;
    *near_x=near;*far_x=(far+far_n/2)/far_n;
    return magnitude_i(*far_x-previous_far)<=14;
}

/* Look along the last measured stripe, accepting one interruption bracketed by
   two visible stems. Neither a gap in the distance nor a junction alone is
   permission to follow an extrapolated line into empty space. */
static int interrupted_guide(const Pixel *im,int t,int near,int far,int *nx,int *fx,void (*service)(void)){
    int near_sum=0,far_sum=0,nn=0,nf=0,run=0,missing=0,longest=0,breaks=0;
    int dark=0,darkest=0,before=0,after=0,last=-1,last_y=0;
    for(int y=118;y>=10;y-=2){
        if(service && !(y&15))service();
        int expected=bound(far+(near-far)*(y-24)/76,3,WIDTH-4);
        int x=narrow_centre(im+y*WIDTH,t,expected,11);
        if(x==-2)return 0;
        if(x<0){
            if(!run)continue;
            missing++;
            if(missing>23)return 0;
            if(!stripe(im+y*WIDTH,expected,t) && !stripe(im+y*WIDTH,expected-2,t) &&
               !stripe(im+y*WIDTH,expected+2,t))dark++;
            continue;
        }
        if(last>=0 && magnitude_i(x-last)>2+(last_y-y)/4)return 0;
        if(missing>=2){
            if(++breaks>1)return 0;
            before=run;after=0;longest=missing;darkest=dark;
        }
        if(breaks)after++;
        missing=dark=0;run++;last=x;last_y=y;
        if(y>=90){near_sum+=x;nn++;}
        if(y<=36){far_sum+=x;nf++;}
    }
    if(breaks!=1 || before<4 || after<4 || nn<4 || nf<8 || run<25 ||
       longest<2 || darkest<2 || missing>3)return 0;
    *nx=(near_sum+nn/2)/nn;*fx=(far_sum+nf/2)/nf;
    return magnitude_i(*nx-near)<=11 && magnitude_i(*fx-far)<=11;
}
/* A previously confirmed gap can slide below the near measuring band. Use
   only the narrow outgoing stem, measured in separated far and mid bands.
   The caller bounds this mode by odometry and time since two-field gap proof. */
static int leaving_gap(const Pixel *im,int t,int near,int far,int *nx,int *fx,void (*service)(void)){
    if(magnitude_i(near-far)>12)return 0;
    int upper=0,middle=0,nu=0,nm=0,last=-1;
    for(int y=12;y<=68;y+=2){
        if(service && !(y&15))service();
        int x=narrow_centre(im+y*WIDTH,t,far+(near-far)*(y-24)/76,8);
        if(x<0 || (last>=0 && magnitude_i(x-last)>2))return 0;
        if(y<=32){upper+=x;nu++;}
        if(y>=48){middle+=x;nm++;}
        last=x;
    }
    *fx=upper/nu;int mid=middle/nm;
    *nx=mid+(mid-*fx)*42/36;
    return *nx>2 && *nx<WIDTH-3 && magnitude_i(*nx-near)<=8;
}
static int recover_guide(const Pixel *im,RouteView *v,int near,int far,int leaving,void (*service)(void)){
    if(v->threshold>255)return 0;
    int nx,fx,proof=0;
    if(v->elbow_y<0 && interrupted_guide(im,v->threshold,near,far,&nx,&fx,service))proof=5;
    else if(v->elbow_y<0 && !v->valid && edge_recovery(im,v->threshold,near,far,&nx,&fx,service))proof=4;
    else if(leaving && (v->valid!=1 || magnitude_i(v->near_x-near)>12) &&
            leaving_gap(im,v->threshold,near,far,&nx,&fx,service)){proof=6;v->elbow_y=-1;}
    if(proof){v->near_x=nx;v->far_x=fx;v->valid=2;}
    return proof;
}
