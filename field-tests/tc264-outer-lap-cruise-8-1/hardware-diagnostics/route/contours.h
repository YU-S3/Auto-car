#ifndef ROUTE_CONTOURS_H
#define ROUTE_CONTOURS_H
/* Run boundaries on the actual 96-column camera grid. A boundary pair must
   bracket one continuous stripe; two separate flanks are ambiguous here. */
typedef struct { short left,right,ink,runs; } ScanRow;
enum Icon { NO_ICON,LAMP,DIODE,CAPACITOR,BATTERY,SWITCH,RESISTOR,UNKNOWN_ICON,ICON_COUNT };
enum { PROFILE_ROWS=11, PROFILE_SIZE=PROFILE_ROWS*4 };
typedef struct { unsigned char kind; signed char profile[PROFILE_SIZE]; } IconTemplate;

static void scan_contours(const Pixel *im,int t,ScanRow *rows,void (*service)(void)){
    for(int y=0;y<HEIGHT;y++){
        if(service && !(y&7))service();
        ScanRow r={WIDTH,-1,0,0};
        for(int x=0;x<WIDTH;){
            if(im[y*WIDTH+x]<t){x++;continue;}
            int a=x++;
            while(x<WIDTH && im[y*WIDTH+x]>=t)x++;
            if(x-a<2)continue;
            if(!r.runs)r.left=a;
            r.right=x-1;r.ink+=x-a;r.runs++;
        }
        rows[y]=r;
    }
}
static int single_guide(ScanRow r){
    return r.runs==1 && r.left>0 && r.right<WIDTH-1 && r.ink>=2 && r.ink<=17;
}
/* Score both boundaries all the way from the near band into the far band.
   A pair of unrelated local stripes separated by a gap cannot pass. */
static int outgoing_guide(const ScanRow *rows,RouteView *v){
    int last=-1,gap=0,n=0,near=0,far=0,nn=0,nf=0;
    for(int y=109;y>=48;y--){
        ScanRow r=rows[y];
        if(!single_guide(r)){if(++gap>3)return 0;continue;}
        int x=(r.left+r.right)/2;
        if(last>=0 && magnitude_i(x-last)>2+gap)return 0;
        last=x;gap=0;n++;
        if(y>=88){near+=x;nn++;}
        if(y<=70){far+=x;nf++;}
    }
    if(n<54 || nn<18 || nf<18)return 0;
    near/=nn;far/=nf;
    if(magnitude_i(near-far)>12 || near<7 || near>88 || far<12 || far>83)return 0;
    v->near_x=near;v->far_x=far;v->support=n>61?61:n;v->valid=1;
    return 1;
}
/* Normalise left and right boundary excursions and white ink relative to
   the incoming and outgoing stems. The fourth channel describes holes. */
static int icon_profile(const ScanRow *rows,int cy,int h,signed char *v){
    ScanRow a=rows[cy-h],b=rows[cy+h];
    if(!single_guide(a)||!single_guide(b))return 0;
    int xa=(a.left+a.right)/2,xb=(b.left+b.right)/2;
    if(magnitude_i(xa-xb)>16)return 0;
    int wide=0,minimum_span=(a.ink+b.ink)/2+5;
    for(int j=0;j<PROFILE_ROWS && wide<2;j++){
        ScanRow r=rows[cy-h+(2*h*(2*j+1))/(2*PROFILE_ROWS)];
        if(r.runs && r.right-r.left+1>=minimum_span)wide++;
    }
    if(wide<2)return 0;
    for(int j=0;j<PROFILE_ROWS;j++){
        int k=2*j+1;
        ScanRow r=rows[cy-h+(2*h*k)/(2*PROFILE_ROWS)];
        int x=xa+(xb-xa)*k/(2*PROFILE_ROWS);
        v[4*j]=r.runs?bound((x-r.left)*24/h,-32,50):0;
        v[4*j+1]=r.runs?bound((r.right-x)*24/h,-32,50):0;
        v[4*j+2]=bound(r.ink*24/h,0,70);
        v[4*j+3]=8*bound(r.runs,0,6);
    }
    return 1;
}
static int icon_class(const ScanRow *rows,const IconTemplate *bank,int count,void (*service)(void)){
    /* Acceptance ends at 140 with a 20-point runner-up margin. Distances
       of 160 and above have identical effects on all classifications. */
    int score[ICON_COUNT];for(int j=0;j<ICON_COUNT;j++)score[j]=160;
    int found=0;
    for(int cy=34;cy<=91;cy+=3){
        if(service)service();
        for(int h=10;h<=34;h+=3){
            if(cy-h<2 || cy+h>=HEIGHT-1)continue;
            signed char p[PROFILE_SIZE];
            if(!icon_profile(rows,cy,h,p))continue;
            found=1;
            int sides=0;
            for(int j=2;j<=8;j++)
                if(p[4*j]>=5 && p[4*j+1]>=5 && p[4*j+3]==8)sides++;
            for(int i=0;i<count;i++){
                int kind=bank[i].kind;
                if(kind==RESISTOR && sides<5)continue;
                int e=0,limit=score[kind];
                /* Each term is nonnegative; no remaining term can improve a
                   losing score. Check per four channels for a bounded loop. */
                for(int j=0;j<PROFILE_SIZE && e<limit;j+=4){
                    for(int k=0;k<4;k++)e+=magnitude_i(p[j+k]-bank[i].profile[j+k]);
                }
                if(e<limit)score[kind]=e;
            }
        }
    }
    int best=UNKNOWN_ICON,first=99999,second=99999;
    for(int i=LAMP;i<UNKNOWN_ICON;i++){
        if(score[i]<first){second=first;first=score[i];best=i;}
        else if(score[i]<second)second=score[i];
    }
    return first<=140 && second-first>=20?best:(found?UNKNOWN_ICON:NO_ICON);
}
#endif
