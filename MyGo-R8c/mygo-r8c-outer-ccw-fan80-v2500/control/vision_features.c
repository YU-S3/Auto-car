/**
 * @file vision_features.c
 * @brief 轮廓扫描、图标模板匹配、元件遮挡包络提取及双场视觉恢复实现。
 *
 * 对应实车版 cruise-8-1 的 contours.h / far_guide.h / gap_guide.h / long_stem.h /
 * upper_fit.h / features.c，汇总为可直接编译链接的标准 C 模块（无独立 Flash 跳转表开销）。
 */
#include "vision_features.h"
#include "control_math.h"

/* ==================== 轮廓扫描与图标模板分类 ==================== */

#ifndef MYGO_ENABLE_ICON_CLASS
#define MYGO_ENABLE_ICON_CLASS 0
#endif

/* 逐行提取亮像素游程的左右外包络、有效白像素总和与游程段数 */
typedef struct { short left, right, ink, runs; } ScanRow;
enum Icon { NO_ICON, LAMP, DIODE, CAPACITOR, BATTERY, SWITCH, RESISTOR, UNKNOWN_ICON, ICON_COUNT };
#if MYGO_ENABLE_ICON_CLASS
enum { PROFILE_ROWS = 11, PROFILE_SIZE = PROFILE_ROWS * 4 };
typedef struct { unsigned char kind; signed char profile[PROFILE_SIZE]; } IconTemplate;

/* 由 make_icons.py 离线生成的赛道印刷元件归一化轮廓模板库（仅用于记录，不参与转向控制） */
static const IconTemplate templates[] = {
    {LAMP,{2,2,5,8,6,10,17,8,12,14,27,8,14,17,24,16,16,18,31,24,17,18,21,24,17,17,28,24,16,16,26,16,14,13,19,16,9,9,19,8,2,3,6,8}}, /* 左置灯泡 */
    {DIODE,{2,2,6,8,3,17,18,16,18,15,34,8,13,11,25,8,8,6,16,8,18,18,36,8,17,3,21,8,12,3,17,8,18,3,18,16,40,2,35,16,3,2,6,8}}, /* 左岔口二极管 */
    {CAPACITOR,{2,3,7,8,18,3,14,16,28,3,28,16,29,2,30,16,29,-11,16,16,34,-11,21,16,34,-11,21,16,29,-11,16,16,29,3,30,16,18,3,16,16,3,2,7,8}}, /* 底边电容 */
    {SWITCH,{2,3,7,8,5,4,11,8,6,6,13,8,5,5,12,8,8,0,9,8,10,-1,9,8,12,-3,9,8,13,-5,9,8,15,3,18,16,16,6,22,16,4,5,11,8}}, /* 右侧开关 */
    {DIODE,{3,4,8,8,13,15,29,8,15,15,31,8,13,12,26,8,11,10,22,8,23,8,24,16,24,6,19,16,21,5,16,16,25,15,37,16,16,14,31,8,3,3,7,8}}, /* 顶边二极管 */
    {BATTERY,{2,2,6,8,10,5,17,8,6,11,19,8,19,5,25,8,11,20,32,8,0,0,0,0,10,11,23,8,17,9,9,16,19,15,35,8,1,21,24,8,1,3,6,8}}, /* 右侧电池 */
    {DIODE,{23,11,35,8,20,11,32,8,14,11,27,8,10,10,22,8,5,6,12,8,25,10,37,8,10,5,16,8,15,5,20,16,18,5,20,16,37,4,30,16,2,4,7,8}}, /* 底边二极管 */
    {RESISTOR,{2,2,6,8,0,10,12,8,6,11,18,8,6,10,17,8,7,9,17,8,7,9,17,8,7,9,17,8,7,10,18,8,7,9,17,8,2,8,12,8,3,1,6,8}}, /* 顶边电阻 */
};
#endif

/* 全图逐行扫描连通亮段（过滤单像素噪点） */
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

/* 判断某一行是否为单一、未触边且宽度合理的标准白线 (width 2..17) */
static int single_guide(ScanRow r){
    return r.runs==1 && r.left>0 && r.right<WIDTH-1 && r.ink>=2 && r.ink<=17;
}

/* 弯道出弯长边验证：要求从近端 y=109 到远端 y=48 连续单条白线贯通，防止断开的杂散白块误触发出弯 */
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
    if(magnitude_i(near-far)>12)return 0;
    v->near_x=near;v->far_x=far;v->support=n>61?61:n;v->valid=1;
    return 1;
}

#if MYGO_ENABLE_ICON_CLASS
/* 相对上下端口窄茎归一化图标的左/右边界外扩量、白像素量及段数（4 通道 × 11 行） */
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

/* 滑窗匹配模板库（最佳 L1 距离 <= 140 且领先第二名 >= 20 分才判为有效类别） */
static int icon_class(const ScanRow *rows,const IconTemplate *bank,int count,void (*service)(void)){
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
                /* 各项差值均非负，一旦超过当前最优分数即可提前剪枝 */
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

/* ==================== 近端元件包络 + 远端窄茎提取 ==================== */

/* 当近端印刷元件遮蔽引导线双边时，追踪带收肩结构的对称宽包络并要求其顶部汇入连续远端窄茎 */
static int component_rows(const ScanRow *rows,RouteView *v){
    int axis=-1,near_sum=0,near_count=0,split=0,body=0,shoulder=0,widest=0;
    int y=116;
    for(;y>=22;y-=2){
        ScanRow r=rows[y];
        int width=r.right-r.left+1,centre=(r.left+r.right)/2;
        int broad=r.left>0 && r.right<WIDTH-1 && width>=14 && width<=66 &&
                  r.runs && r.runs<=5 && (axis<0 || magnitude_i(centre-axis)<=4);
        if(!broad){
            if(body)break;
            if(y<=88)return 0;
            continue;
        }
        axis=centre;body++;
        if(width>widest)widest=width;
        if(y>=84){near_sum+=axis;near_count++;}
        if(r.runs>=2 && width-r.ink>=4)split++;
        shoulder=width;
    }
    /* 拒绝无收肩特征的平行双线或被图像边缘裁剪的轮廓 */
    if(near_count<5 || body<10 || split<4 || shoulder>widest-8)return 0;
    int stem=0,far_sum=0,far_count=0,gap=0;
    for(;y>=6;y-=2){
        ScanRow r=rows[y];
        int centre=(r.left+r.right)/2;
        if(single_guide(r) && r.ink<=13 && magnitude_i(centre-axis)<=3+gap){
            axis=centre;stem++;gap=0;
            if(y<=32){far_sum+=axis;far_count++;}
        }else if(++gap>(stem?3:1))return 0;
    }
    if(stem<12 || far_count<8)return 0;
    int near_x=near_sum/near_count,far_x=far_sum/far_count;
    if(magnitude_i(near_x-far_x)>12)return 0;
    v->near_x=near_x;v->far_x=far_x;v->valid=1;v->elbow_y=-1;
    return OBJECT_GUIDE;
}

/* ==================== 断线/偏边/出间隙恢复 ==================== */

/* 在行内 predicted±tolerance 走廊中寻找唯一窄白条纹中心（>=0 找到，-1 未找到，-2 多候选歧义） */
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

/* 边缘大偏离恢复 (proof=4)：当主循迹因侧偏过大丢失时，从近端全宽搜索窄线并向上走廊外推 */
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
        /* 上下锚点均值分别位于第 88 行与第 108 行 */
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

/* 断线跨越恢复 (proof=5)：沿上一可靠引导线连线搜索，仅允许存在 1 处被前后有效窄茎夹住的暗间隙 */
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
            if(!vision_stripe(im+y*WIDTH,expected,t) && !vision_stripe(im+y*WIDTH,expected-2,t) &&
               !vision_stripe(im+y*WIDTH,expected+2,t))dark++;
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

/* 离开断线间隙恢复 (proof=6)：间隙刚滑入近端视野时，仅依据中/远端清晰窄茎反推近端预测位置 */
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

/* ==================== 贯通窄茎与上沿窄茎双场配对 ==================== */

enum { TOP=16, BOTTOM=96, STEP=4, ROWS=(BOTTOM-TOP)/STEP+1 };
enum { UPPER_ROWS=13 };
enum { UPPER_SHIFTS=2, UPPER_SAMPLES=UPPER_ROWS+UPPER_SHIFTS };
typedef struct { int n, x[ROWS]; } Stem;

/* 提取两侧暗背景对比度 >= 24 的窄亮条纹中心列表 */
static int stripes(const Pixel *row,int threshold,unsigned char *centres){
    int count=0;
    for(int x=0;x<WIDTH;){
        if(row[x]<threshold){x++;continue;}
        int a=x++;
        while(x<WIDTH && row[x]>=threshold)x++;
        int w=x-a;
        if(w<2 || w>13 || a<2 || x>WIDTH-2)continue;
        int bright=row[(a+x-1)/2],left=row[a-2],right=row[x+1];
        if(bright-left>=24 && bright-right>=24)centres[count++]=(unsigned char)((a+x-1)/2);
    }
    return count;
}

/* 近端有多个杂乱窄特征干扰时，寻找唯一贯通 y=16..96 且无长横臂的直线窄茎 (proof=7) */
static int through_stem(const Pixel *im,RouteView v,Stem *result,void (*service)(void)){
    if(v.threshold>255 || v.elbow_y>=0 || (v.valid && v.side_y>=0))return 0;
    unsigned char centres[ROWS][WIDTH/3+1];int counts[ROWS];
    for(int j=0;j<ROWS;j++){
        if(service && !(j%4))service();
        counts[j]=stripes(im+(TOP+j*STEP)*WIDTH,v.threshold,centres[j]);
    }
    /* 仅当近端确实存在多候选干扰时才启用本兜底追踪 */
    int clutter=0;unsigned char scratch[WIDTH/3+1];
    for(int y=88;y<=116;y+=4)
        if(stripes(im+y*WIDTH,v.threshold,scratch)>=2)clutter++;
    if(clutter<3)return 0;
    int candidates=0;
    for(int k=0;k<counts[0];k++){
        if(service)service();
        Stem path={0};int prev=centres[0][k],last_row=0,misses=0;
        path.x[0]=prev;path.n=1;
        for(int j=1;j<ROWS;j++){
            int next=-1;
            for(int i=0;i<counts[j];i++){
                int x=centres[j][i];
                if(magnitude_i(x-prev)>3*(j-last_row))continue;
                if(next>=0){next=-2;break;}
                next=x;
            }
            path.x[j]=next;
            if(next==-2 || (next<0 && (misses++ || j==ROWS-1)))break;
            if(next<0)continue;
            prev=next;last_row=j;path.n++;
        }
        if(last_row!=ROWS-1 || path.n<ROWS-1)continue;
        int dx=prev-path.x[0],aligned=1;
        if(magnitude_i(dx)>22)continue;
        for(int j=1;j<ROWS-1;j++)
            if(path.x[j]>=0 && magnitude_i((path.x[j]-path.x[0])*(ROWS-1)-dx*j)>3*(ROWS-1))aligned=0;
        if(!aligned)continue;
        /* 沿着胜出轴线自身检查是否存在长横臂（防止跨过直角岔口） */
        int transverse=0;
        for(int y=TOP;y<=116;y+=2){
            int l,r,cx=path.x[0]+dx*(y-TOP)/(BOTTOM-TOP);
            vision_width_at(im,y,cx,v.threshold,&l,&r);
            transverse=(l>=32 || r>=32)?transverse+1:0;
            if(transverse>=2){aligned=0;break;}
        }
        if(!aligned)continue;
        /* 轴线延长到近端合并条纹处时，必须仍能命中有限宽度的亮块 */
        int contacts=0;
        for(int y=98;y<=114;y+=2){
            int l,r,cx=path.x[0]+dx*(y-TOP)/(BOTTOM-TOP);
            int w=vision_width_at(im,y,cx,v.threshold,&l,&r);
            if(w>=2 && w<=40 && cx-l>0 && cx+r<WIDTH-1)contacts++;
        }
        if(contacts<4)continue;
        if(++candidates>1)return 0;
        *result=path;
    }
    return candidates;
}

/* 采集图像上端 y=12..68 的唯一窄条纹列位置（-1 缺测，-2 多候选歧义） */
static void upper_columns(const Pixel *im,int cut,int xs[UPPER_SAMPLES],void (*service)(void)){
    unsigned char centres[WIDTH/3+1];
    for(int i=0;i<UPPER_SAMPLES;i++){
        if(service && !(i&3))service();
        int n=stripes(im+(12+4*i)*WIDTH,cut,centres);
        xs[i]=n==1?centres[0]:(n?-2:-1);
    }
}

/* 检验上端滑窗内窄茎的共线性，并确认其正下方近端存在未触边的宽印刷元件本体 (proof=8) */
static int upper_stem(const Pixel *im,int cut,const int xs[UPPER_SAMPLES],int start){
    int count=0,first=-1,last=-1;
    for(int i=0;i<start+UPPER_ROWS;i++){
        if(xs[i]==-2)return 0;
        if(i>=start && xs[i]>=0){if(first<0)first=i;last=i;count++;}
    }
    if(count<UPPER_ROWS-1 || magnitude_i(xs[last]-xs[first])>12)return 0;
    for(int i=first;i<=last;i++){
        int expected=xs[first]+(xs[last]-xs[first])*(i-first)/(last-first);
        if(xs[i]>=0 && magnitude_i(xs[i]-expected)>2)return 0;
    }
    int contacts=0,upper_contact=0;
    for(int y=68;y<=116;y+=4){
        int edge_l,edge_r;
        if(vision_width_at(im,y,0,cut,&edge_l,&edge_r)>=22 ||
           vision_width_at(im,y,WIDTH-1,cut,&edge_l,&edge_r)>=22)return 0;
        int l,r;
        int axis=xs[last]+(xs[last]-xs[first])*(y-(12+4*last))/(4*(last-first));
        int w=vision_width_at(im,y,axis,cut,&l,&r);
        if(w>=14 && w<=56 && axis-l>1 && axis+r<WIDTH-2){
            contacts++;
            if(y<=84)upper_contact=1;
        }
    }
    return contacts>=4 && upper_contact;
}

/* ==================== 上半场线拟合 (RANSAC + 双场一致性) ==================== */

enum { FIT_ROWS=17, FIT_FIRST_Y=6, FIT_STEP=4 };
typedef struct { int x16, slope16; unsigned mask; } UpperFit; /* x16 为 1/16 像素定点数，参考行 y=46 */

/* 对 y=6..70 上半场单窄条纹执行两点一致性 RANSAC 直线拟合与最小二乘精修 */
static int fit_upper(const Pixel *im,UpperFit *fit,void (*service)(void)){
    int x[FIT_ROWS],ambiguous=0,usable=0;
    for(int i=0;i<FIT_ROWS;i++){
        if(service && !(i&3))service();
        const Pixel *row=im+(FIT_FIRST_Y+i*FIT_STEP)*WIDTH;
        int sum=row[0],peak=0;
        for(int j=1;j<WIDTH;j++){
            int pair=row[j]<row[j-1]?row[j]:row[j-1];
            if(pair>peak)peak=pair;
            sum+=row[j];
        }
        int mean=sum/WIDTH;
        unsigned char centres[WIDTH/3+1];
        int n=peak-mean>=28?stripes(row,mean+(peak-mean)/2,centres):0;
        if(n>1 && ++ambiguous>=3)return 0;
        x[i]=n==1?centres[0]:-1;
        usable+=n==1;
    }
    if(usable<9)return 0;

    int best=0,best_cost=10000;unsigned mask=0;
    for(int a=0;a<FIT_ROWS-7;a++){
        if(service && !(a&3))service();
        if(x[a]<0)continue;
        for(int b=a+7;b<FIT_ROWS;b++){
            if(x[b]<0)continue;
            int slope=(x[b]-x[a])*16/(b-a);
            if(magnitude_i(slope)>40)continue;
            int count=0,cost=0;unsigned inliers=0;
            for(int i=0;i<FIT_ROWS;i++){
                if(x[i]<0)continue;
                int residual=magnitude_i(16*(x[i]-x[a])-slope*(i-a));
                if(residual>48)continue;
                count++;cost+=residual;inliers|=1u<<i;
            }
            if(count>best || (count==best && cost<best_cost)){
                best=count;best_cost=cost;mask=inliers;
            }
        }
    }
    if(best<9 || best*4<usable*3)return 0;
    int first=-1,last=-1,si=0,sx=0,sii=0,six=0;
    for(int i=0;i<FIT_ROWS;i++)if(mask&(1u<<i)){
        if(first<0)first=i;
        if(last>=0 && i-last>4)return 0;
        last=i;si+=i;sx+=x[i];sii+=i*i;six+=i*x[i];
    }
    if(last-first<8 || first>7 || last<10)return 0;
    int slope=16*(best*six-si*sx)/(best*sii-si*si);
    fit->x16=(16*sx+slope*(10*best-si))/best;
    fit->slope16=slope;fit->mask=mask;

    /* 沿拟合线延拓，拒绝存在通向图像边缘横臂（岔口/转弯）的帧 */
    int cut=vision_adaptive_cut(im),crossings=0;
    for(int y=30;y<HEIGHT;y+=3){
        if(service && !(y%12))service();
        int axis=(fit->x16+slope*(y-(FIT_FIRST_Y+10*FIT_STEP))/FIT_STEP+8)/16;
        int left,right;
        if(!vision_width_at(im,y,axis,cut,&left,&right))continue;
        if((left>=24 && axis-left<=1) || (right>=24 && axis+right>=WIDTH-2)){
            if(++crossings>=2)return 0;
        }
    }
    return 1;
}

/* 校验两场独立图像的上半场拟合线段在公共内点上的最大偏差 <= 4 像素 (proof=9, valid=4) */
static int matched_upper_fit(const Pixel *a,const Pixel *b,RouteView *v,RouteView other,void (*service)(void)){
    UpperFit f,g;
    if(v->side_y>=0 || other.side_y>=0 || !fit_upper(a,&f,service) || !fit_upper(b,&g,service))return 0;
    unsigned overlap=f.mask & g.mask;int common=0;
    for(int i=0;i<FIT_ROWS;i++)if(overlap&(1u<<i)){
        int difference=f.x16-g.x16+(i-10)*(f.slope16-g.slope16);
        if(magnitude_i(difference)>64)return 0;
        common++;
    }
    if(common<8)return 0;
    int axis=(f.x16+g.x16+16)/32;
    if((v->valid && magnitude_i(v->far_x-axis)>8) ||
       (other.valid && magnitude_i(other.far_x-axis)>8))return 0;
    v->near_x=v->far_x=axis;v->valid=4;
    return 9;
}

/* ==================== 对外多特征与双场接口 ==================== */

/* 先验无关的特征提取：先在决策前提取基础视图，再按需进行图标分类、出弯长边和遮挡元件分析 */
int vision_analyse(const Pixel *im,RouteView *v,int edge_mode,int *icon,void (*service)(void)){
    *v=route_view_guided(im,(edge_mode&FIND_FAR_ONLY)!=0,service);
    return vision_analyse_features(im, v, edge_mode, icon, service);
}

int vision_analyse_features(const Pixel *im,RouteView *v,int edge_mode,int *icon,void (*service)(void)){
    ScanRow rows[HEIGHT];
    if(icon)*icon=NO_ICON;
    if(!(edge_mode&(FIND_EXIT|FIND_COMPONENT)) && (!MYGO_ENABLE_ICON_CLASS || !icon))return 0;
    scan_contours(im,v->threshold,rows,service);
#if MYGO_ENABLE_ICON_CLASS
    if(icon){
        *icon=icon_class(rows,templates,(int)(sizeof templates/sizeof *templates),service);
        if(*icon==UNKNOWN_ICON || *icon==RESISTOR || *icon==NO_ICON){
            if(v->valid==1 && v->support>=48 && v->side_y<0 &&
               v->diode_y>=40 && v->diode_y<=85 && *icon!=RESISTOR)*icon=DIODE;
            else if(v->side_y>=40 || v->elbow_y>=40)*icon=NO_ICON;
        }
    }
#endif
    if((edge_mode&FIND_EXIT) && outgoing_guide(rows,v))return 1;
    return (edge_mode&FIND_COMPONENT)?component_rows(rows,v):0;
}

int vision_component_guide(const Pixel *im,RouteView *v,void (*service)(void)){
    ScanRow rows[HEIGHT];
    scan_contours(im,v->threshold,rows,service);
    return component_rows(rows,v);
}

int vision_agree_on_guide(RouteView a,RouteView b){
    return magnitude_i(a.near_x-b.near_x)<=5 && magnitude_i(a.far_x-b.far_x)<=5;
}

int vision_recover_guide(const Pixel *im,RouteView *v,int near,int far,int leaving,void (*service)(void)){
    if(v->threshold>255)return 0;
    int nx,fx,proof=0;
    if(v->elbow_y<0 && interrupted_guide(im,v->threshold,near,far,&nx,&fx,service))proof=5;
    else if(v->elbow_y<0 && !v->valid && edge_recovery(im,v->threshold,near,far,&nx,&fx,service))proof=4;
    else if(leaving && (v->valid!=1 || magnitude_i(v->near_x-near)>12) &&
            leaving_gap(im,v->threshold,near,far,&nx,&fx,service)){proof=6;v->elbow_y=-1;}
    if(proof){v->near_x=nx;v->far_x=fx;v->valid=2;}
    return proof;
}

/* 连续两场独立 DMA 图像的无先验/弱先验配对：按贯通茎(7) -> 断线(5) -> 上沿列(8) -> 上沿拟合(9) 逐级尝试 */
int vision_current_pair(const Pixel *first,const Pixel *second,RouteView *v,void (*service)(void)){
    if(v->elbow_y>=0 || (v->valid==1 && v->support>=35))return 0;
    Stem a,b;
    int nx=0,fx=0,proof=0;
    if(through_stem(first,*v,&a,service))proof=7;
    else if(v->side_y<0 && v->threshold<256){
        nx=narrow_centre(first+106*WIDTH,v->threshold,48,WIDTH);
        fx=narrow_centre(first+24*WIDTH,v->threshold,48,WIDTH);
        if(nx>=0 && fx>=0 && magnitude_i(nx-fx)<=12 &&
           interrupted_guide(first,v->threshold,nx,fx,&nx,&fx,service))proof=5;
    }
    RouteView other=route_view_serviced(second,service);
    if(other.elbow_y>=0)return 0;
    if(!proof){
        if(v->valid)return v->valid==2?matched_upper_fit(first,second,v,other,service):0;
        int ax[UPPER_SAMPLES],bx[UPPER_SAMPLES];
        upper_columns(first,v->threshold,ax,service);
        upper_columns(second,other.threshold,bx,service);
        for(int start=0;start<=UPPER_SHIFTS;start++){
            if(!upper_stem(first,v->threshold,ax,start) ||
               !upper_stem(second,other.threshold,bx,start))continue;
            int sum=0,common=0;
            for(int i=start;i<start+UPPER_ROWS;i++){
                if(ax[i]<0 || bx[i]<0)continue;
                if(magnitude_i(ax[i]-bx[i])>2){common=0;break;}
                sum+=ax[i]+bx[i];common++;
            }
            if(common<UPPER_ROWS-1)continue;
            v->valid=4;v->far_x=(sum+common)/(2*common);
            v->near_x=other.valid==1 && magnitude_i(other.near_x-v->far_x)<=10?
                      other.near_x:v->far_x;
            return 8;
        }
        return matched_upper_fit(first,second,v,other,service);
    }
    if(proof==7){
        if(!through_stem(second,other,&b,service))return 0;
        int common=0;
        for(int i=0;i<ROWS;i++)if(a.x[i]>=0 && b.x[i]>=0){
            if(magnitude_i(a.x[i]-b.x[i])>3)return 0;
            common++;
        }
        if(common<ROWS-2)return 0;
        nx=b.x[ROWS-1];fx=b.x[0];
    }else{
        int n,f;
        if(other.side_y>=0 || !interrupted_guide(second,other.threshold,nx,fx,&n,&f,service) ||
           magnitude_i(n-nx)>3 || magnitude_i(f-fx)>3)return 0;
        nx=n;fx=f;
    }
    v->valid=proof==7?3:2;v->near_x=nx;v->far_x=fx;
    return proof;
}
