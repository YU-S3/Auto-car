/* Fixed-size, freestanding route detector shared by the target and PC replay.
   Input is rotated to put the vehicle at the bottom. All lateral units are
   pixels on the 96-column analysis grid. */
#ifndef SERVICE_WHEELS
#define SERVICE_WHEELS() ((void)0)
#endif
enum { WIDTH=96, HEIGHT=120 };
typedef unsigned char Pixel;
typedef struct { int valid, near_x, far_x, elbow_y, side_y, diode_y, threshold, support; } RouteView;
static inline int bound(int x,int lo,int hi){return x<lo?lo:x>hi?hi:x;}
static int magnitude_i(int x){return x<0?-x:x;}
static int adaptive_cut(const Pixel *im){
    int hist[32]={0}, total=0;
    for(int y=16;y<116;y+=3) for(int x=4;x<92;x+=2){hist[im[y*WIDTH+x]>>3]++;total++;}
    int bg=0,ink=31,sum=0;
    for(int i=0;i<32;i++){sum+=hist[i];if(sum*2<total)bg=i;if(sum*100>=total*98){ink=i;break;}}
    return (ink-bg<4)?256:((bg+ink)*4+4);
}
static int stripe(const Pixel *row,int x,int t){return x>=0 && x<WIDTH && row[x]>=t;}
static int width_at(const Pixel *im,int y,int x,int t,int *left,int *right){
    const Pixel *row=im+y*WIDTH;
    if(!stripe(row,x,t)){*left=*right=0;return 0;}
    int l=x,r=x;
    while(l>0 && stripe(row,l-1,t))l--;
    while(r+1<WIDTH && stripe(row,r+1,t))r++;
    *left=x-l;*right=r-x;return r-l+1;
}
static RouteView route_view(const Pixel *im){
    RouteView v={0,48,48,-1,-1,-1,0,0};
    int t=adaptive_cut(im);v.threshold=t;
    int x=48, nx=0,nn=0,fx=0,fn=0,upper_x=0,upper_n=0;
    int centre[HEIGHT];
    for(int y=119;y>=0;y--){
        if((y&7)==0)SERVICE_WHEELS();
        const Pixel *row=im+y*WIDTH;
        int best=-1,cost=999;
        for(int j=1;j<WIDTH-1;){
            if(!stripe(row,j,t)){j++;continue;}
            int left=j;while(j<WIDTH && stripe(row,j,t))j++;
            int width=j-left, c=(left+j-1)/2, delta=magnitude_i(x-c);
            if(left<=1 || j>=WIDTH-1 || width<2 || width>17 || delta>(nn?12:32))continue;
            if(delta<cost){cost=delta;best=c;}
        }
        if(best>=0){
            x=best;
            if(y>=88 && y<=109){nx+=x;nn++;}
            if(y>=48 && y<=70){fx+=x;fn++;}
            if(y>=12 && y<=40){upper_x+=x;upper_n++;}
            if(y>=50 && y<=110)v.support++;
        }
        centre[y]=x;
    }
    if(nn<7){
        /* Wide printed components can cover the near scan band. Follow the
           narrow far stripe at reduced speed until the near stripe returns. */
        if(fn>=15 && v.support>=23 && magnitude_i(fx/fn-48)<=17){
            v.near_x=v.far_x=fx/fn;v.valid=2;
        }else if(fn<5 && upper_n<15 && v.support<12){
            /* A close left arm can fill the near band after its incoming stem
               leaves the image. Keep valid=0: this is only supporting evidence. */
            for(int y=100;y<=116;y+=4){
                int l,r;
                width_at(im,y,32,t,&l,&r);
                const Pixel *next=im+(y+2)*WIDTH;
                if(l>=30 && r>=6 && r<=32 && !stripe(im+(y-16)*WIDTH,32,t) &&
                   stripe(next,8,t) && stripe(next,40,t) && !stripe(next,70,t)){
                    v.elbow_y=y;break;
                }
            }
        }
        return v;
    }
    v.near_x=nx/nn;v.far_x=fn>=5?fx/fn:v.near_x;
    v.valid=(v.support>=20);
    if(!v.valid && upper_n>=15 && magnitude_i(upper_x/upper_n-48)<16){
        v.near_x=v.far_x=upper_x/upper_n;v.valid=2;
    }
    for(int y=109;y>=16;y--){
        if((y&7)==0)SERVICE_WHEELS();
        int l,r;int w=width_at(im,y,centre[y],t,&l,&r);
        if(v.side_y<0 && l>20 && r<13){
            v.side_y=y;
            int ahead=0;
            for(int dy=7;dy<60;dy+=3){
                int yy=y-dy;if(yy<1)continue;
                /* Follow the tracked stripe above the junction. An oblique
                   through-line need not cross the junction's exact column. */
                int probe=centre[yy],ll,rr;
                if(magnitude_i(probe-centre[y])<=14){
                    int ww=width_at(im,yy,probe,t,&ll,&rr);
                    if(ww>=2 && ww<=16)ahead++;
                }
            }
            if(ahead<=1)v.elbow_y=y;
        }
        if(w<12 || l<5 || r<5 || w>60 || v.diode_y>=0)continue;
        /* Crossbar below a filled triangle. At increasing distance above the
           tip the triangle must widen on both sides; a single T has no pair. */
        for(int gap=5;gap<=27 && y-gap>=2;gap++){
            int l2,r2,l3,r3;
            int broad=width_at(im,y-gap,centre[y],t,&l2,&r2);
            int neck=width_at(im,y-gap/2,centre[y],t,&l3,&r3);
            if(l2>=4 && r2>=4 && broad>=12 && broad<60 && neck>=2 &&
               neck*3<broad*2 && neck*3<w*2){v.diode_y=y;break;}
        }
    }
    return v;
}
