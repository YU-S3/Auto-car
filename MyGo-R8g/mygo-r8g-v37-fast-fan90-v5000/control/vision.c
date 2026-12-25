/**
 * @file vision.c
 * @brief 单帧灰度图巡线、三带抗反光阈值、加权 RANSAC 抗元器件中线拟合与通用四方向路口识别实现。
 *
 * 处理流程：
 *   1. vision_band_thresholds() 分别对远(0..39)、中(40..79)、近(80..119)三带做直方图分割，抑制反光/大元件干扰；
 *   2. 自底向上 (y=119->0) 追踪连续窄亮条纹；遇空心/多断口/斜腿元件干扰时由 vision_fit_centerline() 跨越恢复主轴；
 *   3. 自近向远 (y=109->16) 扫描左侧横臂、39×27 局部方盒与顶出直行特征，兼容外圈左直角判定；
 *   4. vision_detect_junction() 输出四方向端口掩码与框外臂延伸验证，支撑后续复杂路线拓扑执行。
 */
#include "vision.h"
#include "camera_geom.h"
#include "control_math.h"

/* ==================== 基础二值化与行宽度原语 ==================== */

/* 判断当前视图是否为可支撑全速直道巡航的连续引导线（直道且偏斜 <= 8 像素） */
int cruise_stripe(RouteView v){
    return v.elbow_y<0 && ((v.valid==1 && v.support>=35) || v.valid==3 ||
           v.valid==4 || v.valid==PAIRED_GAP || v.valid==COMPONENT_STEM) &&
           magnitude_i(v.near_x-v.far_x)<=8;
}

/* 统计指定行区间 [y_start, y_end) 的 32-bin 亮度直方图并求中位背景与高亮分位中点 */
static int band_cut(const Pixel *im,int y_start,int y_end,int y_step){
    int hist[32]={0}, total=0;
    for(int y=y_start;y<y_end;y+=y_step){
        for(int x=4;x<92;x+=2){hist[im[y*WIDTH+x]>>3]++;total++;}
    }
    if(!total)return 256;
    int bg=0,ink90=31,ink98=31,sum=0,bright_after_bg=0;
    for(int i=0;i<32;i++){
        sum+=hist[i];
        if(sum*2<total)bg=i;
        if(ink90==31 && sum*100>=total*90)ink90=i;
        if(sum*100>=total*98){ink98=i;break;}
    }
    for(int i=bg+3;i<32;i++)bright_after_bg+=hist[i];
    /* 当亮区面积占比超过 35%（如近端大灯泡/大电池/强顶灯反光）时，改用 90% 分位避免阈值过高漏掉细线 */
    int ink=(bright_after_bg*100>total*35 && ink90-bg>=3)?ink90:ink98;
    /* 对比度过低（亮暗分位差不足 3 个 bin，即 <24 灰度）时返回 256 拒绝二值化 */
    return (ink-bg<3)?256:((bg+ink)*4+4);
}

/* 统计采样区 (y=16..115, x=4..91) 32-bin 亮度直方图，取中位背景与 98% 高亮分位中点作为阈值 */
int vision_adaptive_cut(const Pixel *im){
    int hist[32]={0}, total=0;
    for(int y=16;y<116;y+=3) for(int x=4;x<92;x+=2){hist[im[y*WIDTH+x]>>3]++;total++;}
    int bg=0,ink=31,sum=0;
    for(int i=0;i<32;i++){sum+=hist[i];if(sum*2<total)bg=i;if(sum*100>=total*98){ink=i;break;}}
    /* 对比度过低（亮暗分位差不足 4 个 bin，即 <32 灰度）时返回 256 拒绝二值化 */
    return (ink-bg<4)?256:((bg+ink)*4+4);
}

/* 计算远/中/近三带自适应二值化阈值；单带对比度不足时回退至全图有效阈值 */
void vision_band_thresholds(const Pixel *im,int thresh[3]){
    vision_frame_thresholds(im, thresh);
}

int vision_frame_thresholds(const Pixel *im, int thresh[3]){
    int global_t=vision_adaptive_cut(im);
    thresh[0]=band_cut(im,0,40,2);
    thresh[1]=band_cut(im,40,80,2);
    thresh[2]=band_cut(im,80,120,2);
    for(int b=0;b<3;b++){
        if(thresh[b]>=256)thresh[b]=global_t;
    }
    return global_t;
}

int vision_row_threshold(const int thresh[3],int y){
    if(y<40)return thresh[0];
    if(y<80)return thresh[1];
    return thresh[2];
}

/* 像素越界检查与二值判断 */
int vision_stripe(const Pixel *row,int x,int t){return x>=0 && x<WIDTH && row[x]>=t;}

/* 从中心点 x 向左右扩展，测量同一亮连通段的总宽度及左右臂长 */
int vision_width_at(const Pixel *im,int y,int x,int t,int *left,int *right){
    const Pixel *row=im+y*WIDTH;
    if(!vision_stripe(row,x,t)){*left=*right=0;return 0;}
    int l=x,r=x;
    while(l>0 && vision_stripe(row,l-1,t))l--;
    while(r+1<WIDTH && vision_stripe(row,r+1,t))r++;
    *left=x-l;*right=r-x;return r-l+1;
}

/* ==================== 印刷元件与方盒几何判据 ==================== */

/* 空心印刷元件（如电阻/电感外框）的两条侧边会分别呈现为窄亮条纹；
 * 仅当正前方 12~52 行内连续出现居中的窄主干茎 (width 3..12) 时，才允许采信它们的公共中心轴。 */
static int stem_ahead(const Pixel *im,int y,int x,int t){
    for(int yy=y-12;yy>=0 && yy>=y-52;yy-=8){
        int l,r,w=vision_width_at(im,yy,x,t,&l,&r);
        if(w>=3 && w<=12 && magnitude_i(l-r)<=4){
            int l2,r2,w2;
            if(yy<4)continue;
            w2=vision_width_at(im,yy-4,x,t,&l2,&r2);
            if(w2>=3 && w2<=12 && magnitude_i(l2-r2)<=4)return 1;
        }
    }
    return 0;
}

/* 沿给定方向与步长检查方盒边界：0=无条纹(净空), 1=恰好 1 条完整窄引导线, -1=被边界裁剪或存在多条纹 */
static int box_edge(const Pixel *p,int step,int span,int t){
    int runs=0,width=0;
    if(*p>=t || p[(span-1)*step]>=t)return -1;
    for(int i=1;i<span;i++){
        if(p[i*step]>=t)width++;
        else if(width){
            if(++runs>1 || width<2 || width>17)return -1;
            width=0;
        }
    }
    return runs;
}

/* ==================== 抗元器件局部对比度分类与 RANSAC 中线拟合 ==================== */

enum { FIT_START_Y=10, FIT_END_Y=114, FIT_STEP_Y=2, FIT_N=(FIT_END_Y-FIT_START_Y)/FIT_STEP_Y+1,
       FIT_FAR_END_K=(56-FIT_START_Y)/FIT_STEP_Y };

/* 扫描单行，利用期望线宽表与左右局部对比度提取干净引导线（远重近轻：远4/中3/近2）或对称空心双边(权重1) */
static int classify_row_point(const Pixel *row,int y,int t,int far_only,int min_x,int max_x,int min_contrast,int *out_x){
    if(t>=256 || min_x>max_x)return 0;
    int min_w=vision_min_line_width(y), max_w=vision_max_line_width(y);
    int max_span=vision_max_component_span(y);
    int runs=0, valid_runs=0, valid_x=-1;
    int first_l=WIDTH, last_r=-1, first_w=0, last_w=0, wide_found=0;

    /* 回退到完整亮段起点，避免走廊边界把宽亮区裁成窄线。 */
    int x=min_x;
    if(row[x]>=t){
        while(x>0 && row[x-1]>=t)x--;
    }
    while(x<=max_x){
        if(row[x]<t){x++;continue;}
        int a=x++;
        while(x<WIDTH && row[x]>=t)x++;
        int w=x-a, c=(a+x-1)/2;
        if(w<2 || c<min_x || c>max_x)continue;
        /* 局部对比度校验：防止蓝底渐亮反光伪影混入，要求中心比两侧背景亮 >= min_contrast */
        if(a>=2 && x<=WIDTH-2){
            int bg_l=row[a-2], bg_r=row[x+1];
            if((int)row[c]-bg_l<min_contrast || (int)row[c]-bg_r<min_contrast)continue;
        }
        if(!runs){first_l=a;first_w=w;}
        runs++;last_r=x-1;last_w=w;
        if(w>max_w){wide_found=1;continue;}
        if(a>=1 && x<=WIDTH-1 && w>=min_w){
            valid_x=c;
            valid_runs++;
        }
    }
    if(wide_found)return 0;
    /* 干净窄导线行（远端权重 4、中段权重 3、近端权重 2；far_only 时近端降为 1） */
    if(valid_runs==1 && runs==1){
        *out_x=valid_x;
        if(far_only && y>70)return 1;
        return (y<=55)?4:((y<=85)?3:2);
    }
    /* 对称空心元件（电阻/灯泡/电感，覆盖 2..4 段对称包络与内部交叉笔画）：取对称轴中点并赋低权重 1 */
    int span=last_r-first_l+1;
    if(runs>=2 && runs<=4 && first_l>1 && last_r<WIDTH-2 &&
       span>=14 && span<=max_span && magnitude_i(first_w-last_w)<=6){
        *out_x=(first_l+last_r)/2;
        return 1;
    }
    return 0;
}

/* 自顶向下 (Far-to-Near) 远端主轴拟合：在 y=10..56 干净行上做轻量 RANSAC，输出线性外推预测与锁定的远端状态 */
static int fit_far_anchor(const short *rx,const unsigned char *rw,int *nx_out,int *fx_out,int *inliers_out,
                          long long *fsw_out,long long *fsx_out,long long *fsy_out,
                          long long *fnum_out,long long *fdenom_out){
    int best_cnt=0, best_ia=-1, best_ib=-1;
    for(int ia=0;ia<=FIT_FAR_END_K-4;ia++){
        if(rw[ia]<3)continue;
        int ya=FIT_START_Y+ia*FIT_STEP_Y;
        for(int ib=ia+4;ib<=FIT_FAR_END_K;ib++){
            if(rw[ib]<3)continue;
            int yb=FIT_START_Y+ib*FIT_STEP_Y;
            int dy=yb-ya, dx=rx[ib]-rx[ia];
            if(dy<10 || magnitude_i(dx)*64>80*dy)continue;
            int cnt=0;
            for(int k=0;k<=FIT_FAR_END_K;k++){
                if(rw[k]<3)continue;
                int yk=FIT_START_Y+k*FIT_STEP_Y;
                int pred=rx[ia]+dx*(yk-ya)/dy;
                if(magnitude_i(rx[k]-pred)<=3)cnt++;
            }
            if(cnt>best_cnt){best_cnt=cnt;best_ia=ia;best_ib=ib;}
        }
    }
    if(best_ia<0 || best_cnt<5)return 0;
    int ya=FIT_START_Y+best_ia*FIT_STEP_Y, yb=FIT_START_Y+best_ib*FIT_STEP_Y;
    int dy=yb-ya, dx=rx[best_ib]-rx[best_ia];
    long long sw=0, sy=0, sx=0, syy=0, syx=0;
    int min_y=HEIGHT, max_y=-1, inliers=0;
    for(int k=0;k<=FIT_FAR_END_K;k++){
        if(rw[k]<3)continue;
        int yk=FIT_START_Y+k*FIT_STEP_Y;
        int pred=rx[best_ia]+dx*(yk-ya)/dy;
        if(magnitude_i(rx[k]-pred)<=3){
            long long w=rw[k];
            sw+=w; sy+=w*yk; sx+=w*rx[k];
            syy+=w*yk*yk; syx+=w*yk*rx[k];
            if(yk<min_y)min_y=yk;
            if(yk>max_y)max_y=yk;
            inliers++;
        }
    }
    if(!sw || inliers<5 || max_y-min_y<12)return 0;
    long long denom=sw*syy-sy*sy;
    long long num=(denom>0)?(sw*syx-sy*sx):0;
    int nx=(denom>0)?(int)((sx+(num*(98*sw-sy))/denom)/sw):(int)(sx/sw);
    int fx=(denom>0)?(int)((sx+(num*(58*sw-sy))/denom)/sw):(int)(sx/sw);
    if(magnitude_i(nx-fx)>30)return 0;
    *nx_out=bound(nx,2,WIDTH-3);
    *fx_out=bound(fx,2,WIDTH-3);
    *inliers_out=inliers;
    *fsw_out=sw; *fsx_out=sx; *fsy_out=sy; *fnum_out=num; *fdenom_out=denom;
    return 1;
}

enum {
    EXIT_NEAR_Y=98, EXIT_FAR_Y=58, EXIT_HINT_RADIUS=16,
    EXIT_FAR_MIN_ROWS=16, EXIT_NEAR_MIN_ROWS=12, EXIT_MAX_GAP=3
};

static long long exit_hint_at(int near_hint,int far_hint,int y){
    return far_hint+((long long)near_hint-far_hint)*(y-EXIT_FAR_Y)/(EXIT_NEAR_Y-EXIT_FAR_Y);
}

static int exit_row_point(const Pixel *im,int y,const int thresh[3],long long hint,int left,int right,int *x){
    if(hint < -EXIT_HINT_RADIUS || hint > WIDTH-1+EXIT_HINT_RADIUS)return 0;
    int min_x=bound((int)hint-EXIT_HINT_RADIUS,0,WIDTH-1);
    int max_x=bound((int)hint+EXIT_HINT_RADIUS,0,WIDTH-1);
    if(left>min_x)min_x=left;
    if(right<max_x)max_x=right;
    /* 权重 1 为元件对称轴或降权点，仅接受对比度 >= 24 的干净单线。 */
    int w=classify_row_point(im+y*WIDTH,y,vision_row_threshold(thresh,y),0,min_x,max_x,24,x);
    return w>=2?w:0;
}

static int far_axis_x(int y,long long sw,long long sx,long long sy,long long num,long long denom){
    return (denom>0)?(int)((sx+(num*(y*sw-sy))/denom)/sw):(int)(sx/sw);
}

static ExitStripe field_far_axis(const Pixel *im,const int thresh[3]){
    ExitStripe line={0};
    short xs[FIT_FAR_END_K+1];
    unsigned char weights[FIT_FAR_END_K+1];
    int nx,fx,count;
    long long sw,sx,sy,num,denom;
    for(int k=0;k<=FIT_FAR_END_K;k++){
        int y=FIT_START_Y+k*FIT_STEP_Y,x=-1;
        weights[k]=(unsigned char)classify_row_point(im+y*WIDTH,y,vision_row_threshold(thresh,y),
                                                     1,0,WIDTH-1,14,&x);
        xs[k]=(short)x;
    }
    if(!fit_far_anchor(xs,weights,&nx,&fx,&count,&sw,&sx,&sy,&num,&denom) || count<10)return line;
    /* Check the extrapolation against actual pixels in the middle. Short far
       edges and parallel branches must not supply an invented near line. */
    int middle=0;
    for(int y=58;y<=72;y+=2){
        int x=-1;
        if(classify_row_point(im+y*WIDTH,y,vision_row_threshold(thresh,y),1,0,WIDTH-1,14,&x)>=2 &&
           magnitude_i(x-far_axis_x(y,sw,sx,sy,num,denom))<=4)middle++;
    }
    if(middle<3)return line;
    line.near_x=far_axis_x(EXIT_NEAR_Y,sw,sx,sy,num,denom);
    line.far_x=fx;
    if(line.near_x<0 || line.near_x>=WIDTH)return (ExitStripe){0};
    line.global_axis=1;
    line.far_support=count;
    return line;
}

ExitStripe vision_paired_far_axis(const Pixel *previous,const Pixel *current,const int current_thresholds[3]){
    ExitStripe line=field_far_axis(current,current_thresholds);
    if(!line.far_support)return line;
    int th[3];
    vision_band_thresholds(previous,th);
    ExitStripe prev=field_far_axis(previous,th);
    if(!prev.far_support || magnitude_i(prev.far_x-line.far_x)>5 ||
       magnitude_i(prev.near_x-line.near_x)>5)return (ExitStripe){0};
    return line;
}

ExitStripe vision_exit_stripe(const Pixel *im,int near_hint,int far_hint){
    int thresh[3];
    vision_band_thresholds(im,thresh);
    return vision_exit_stripe_thresholds(im, near_hint, far_hint, thresh);
}

static ExitStripe fit_exit_stripe(const Pixel *im,int near_hint,int far_hint,const int thresh[3],int global){
    ExitStripe exit={.near_x=near_hint,.far_x=far_hint};

    short rx[FIT_FAR_END_K+1];
    unsigned char rw[FIT_FAR_END_K+1];
    for(int k=0;k<=FIT_FAR_END_K;k++){
        int y=FIT_START_Y+k*FIT_STEP_Y;
        int x=-1;
        int weight = global
            ? classify_row_point(im+y*WIDTH,y,vision_row_threshold(thresh,y),0,0,WIDTH-1,24,&x)
            : exit_row_point(im,y,thresh,exit_hint_at(near_hint,far_hint,y),0,WIDTH-1,&x);
        rw[k]=(unsigned char)(weight >= 2 ? weight : 0);
        rx[k]=(short)x;
    }
    int nx,fx,inliers;
    long long sw,sx,sy,num,denom;
    if(!fit_far_anchor(rx,rw,&nx,&fx,&inliers,&sw,&sx,&sy,&num,&denom) ||
       inliers<EXIT_FAR_MIN_ROWS/FIT_STEP_Y)return exit;

    fx=far_axis_x(EXIT_FAR_Y,sw,sx,sy,num,denom);
    long long far_delta=(long long)fx-far_hint;
    if(!global && (far_delta < -EXIT_HINT_RADIUS || far_delta > EXIT_HINT_RADIUS))return exit;

    /* 逐行核实远端密度，隔行采样的拟合内点不能代替真实贯通。 */
    int far_end=FIT_START_Y+FIT_FAR_END_K*FIT_STEP_Y;
    int first_y=0,last_y=-EXIT_MAX_GAP-2,last_x=0,run=0,far_last_y=-1,far_last_x=0;
    for(int y=FIT_START_Y;y<=far_end;y++){
        int pred=far_axis_x(y,sw,sx,sy,num,denom),x;
        long long hint=global ? pred : exit_hint_at(near_hint,far_hint,y);
        if(!exit_row_point(im,y,thresh,hint,pred-3,pred+3,&x))continue;
        if(y-last_y>EXIT_MAX_GAP+1 || magnitude_i(x-last_x)>y-last_y+1){first_y=y;run=0;}
        last_y=y;
        last_x=x;
        run++;
        if(run>=EXIT_FAR_MIN_ROWS && run*5>=4*(y-first_y+1)){
            exit.far_support=run;
            far_last_y=y;
            far_last_x=x;
        }
    }
    if(!exit.far_support)return exit;
    exit.global_axis=global;
    exit.far_x=fx;
    exit.near_x=far_axis_x(EXIT_NEAR_Y,sw,sx,sy,num,denom);

    /* 沿远端轴线检查中段至近端的延续，孤立的近端元件短边不计入实测支撑。 */
    int near_first_y=0,near_last_y=0,near_rows=0,near_residual=0;
    last_y=far_last_y;
    last_x=far_last_x;
    for(int y=last_y+1;y<=EXIT_NEAR_Y+10 && y-last_y<=EXIT_MAX_GAP+1;y++){
        int pred=far_axis_x(y,sw,sx,sy,num,denom),x;
        long long hint=global ? pred : exit_hint_at(near_hint,far_hint,y);
        if(!exit_row_point(im,y,thresh,hint,pred-5,pred+5,&x) ||
           magnitude_i(x-last_x)>y-last_y+1)continue;
        last_y=y;
        last_x=x;
        if(y<EXIT_NEAR_Y-10)continue;
        if(!near_rows)near_first_y=y;
        near_last_y=y;
        near_residual+=x-pred;
        near_rows++;
    }
    if(near_rows>=EXIT_NEAR_MIN_ROWS && near_first_y<=EXIT_NEAR_Y && near_last_y>=EXIT_NEAR_Y &&
       near_rows*5>=4*(near_last_y-near_first_y+1)){
        exit.near_x+=near_residual/near_rows;
        exit.near_support=near_rows;
    }
    return exit;
}

/* Measure the independent full-width line first. Where parallel lines obscure
 * that fit, the projected corridor disambiguates which branch to follow. */
ExitStripe vision_exit_stripe_thresholds(const Pixel *im,int near_hint,int far_hint,const int thresh[3]){
    return vision_exit_for_view(im,near_hint,far_hint,thresh,0);
}

ExitStripe vision_exit_for_view(const Pixel *im,int near_hint,int far_hint,const int th[3],const RouteView *view){
    ExitStripe stripe=fit_exit_stripe(im,near_hint,far_hint,th,1);
    if(stripe.far_support)return stripe;
    stripe=fit_exit_stripe(im,near_hint,far_hint,th,0);
    if(stripe.far_support)return stripe;
    /* A wide component elsewhere in a row can obscure the unique far-axis fit.
     * Verify the all-column tracker against the original pixels of this frame. */
    int nx=0,fx=0;
    if(view && view->valid){nx=view->near_x;fx=view->far_x;}
    else if(!vision_fit_centerline_opts(im,th,0,&nx,&fx,0,0))return stripe;
    if(magnitude_i(nx-near_hint)<4 && magnitude_i(fx-far_hint)<4)return stripe;
    ExitStripe measured=fit_exit_stripe(im,nx,fx,th,0);
    if(measured.far_support>=24){measured.global_axis=1;return measured;}
    return stripe;
}

/* 确定性整数 RANSAC + 加权最小二乘中线拟合（支持 Far-to-Near 远端锚定与 far_only 模式）：
 * 返回值：0=拟合失败；1=单端支撑或 far_only 锁定；2=远端与近端均命中干净内点。 */
int vision_fit_centerline_opts(const Pixel *im,const int thresh[3],int far_only,
                               int *near_x,int *far_x,int *support_out,
                               void (*service)(void)){
    short rx[FIT_N];
    unsigned char rw[FIT_N];
    int total_weight=0, near_pts=0, far_pts=0, far_clean=0;

    for(int i=0;i<FIT_N;i++){
        if(service && (i&7)==0)service();
        int y=FIT_START_Y+i*FIT_STEP_Y;
        int x=-1;
        int w=classify_row_point(im+y*WIDTH,y,vision_row_threshold(thresh,y),far_only,0,WIDTH-1,14,&x);
        rx[i]=(short)x;
        rw[i]=(unsigned char)w;
        if(i<=FIT_FAR_END_K && w>=3)far_clean++;
    }

    if(far_clean>=5){
        int fnx=48, ffx=48, finl=0;
        long long fsw=0, fsx=0, fsy=0, fnum=0, fdenom=0;
        if(fit_far_anchor(rx,rw,&fnx,&ffx,&finl,&fsw,&fsx,&fsy,&fnum,&fdenom)){
            if(far_only){
                *near_x=fnx; *far_x=ffx;
                if(support_out)*support_out=bound(finl*3,0,61);
                return 1;
            }
            /* 用远端主轴向近端投影 +/-10 px 走廊，剔除与远端不连续的近处短直线/斜边干扰 */
            for(int k=FIT_FAR_END_K+1;k<FIT_N;k++){
                if(!rw[k])continue;
                int yk=FIT_START_Y+k*FIT_STEP_Y;
                int pred=(fdenom>0)?(int)((fsx+(fnum*(yk*fsw-fsy))/fdenom)/fsw):(int)(fsx/fsw);
                if(magnitude_i(rx[k]-pred)>10)rw[k]=0;
            }
        }
    }

    for(int i=0;i<FIT_N;i++){
        int w=rw[i], y=FIT_START_Y+i*FIT_STEP_Y;
        total_weight+=w;
        if(w>0){
            if(y>=70)near_pts++;
            if(y<=50)far_pts++;
        }
    }
    if(total_weight<18 || (near_pts<2 && far_pts<2))return 0;

    int best_score=0, best_ia=-1, best_ib=-1, best_inliers=0;
    /* 先尝试跨上下半区采样（鲁棒跨越中部元器件），若单侧缺失则退化至同区长间距采样 */
    for(int pass=0;pass<2 && best_score<28;pass++){
        int a_end=(pass==0)?FIT_N/2:FIT_N-8;
        for(int ia=0;ia<a_end;ia+=2){
            if(service && (ia&3)==0)service();
            if(!rw[ia])continue;
            int ya=FIT_START_Y+ia*FIT_STEP_Y;
            int b_start=(pass==0)?FIT_N/2:ia+8;
            for(int ib=b_start;ib<FIT_N;ib+=2){
                if(!rw[ib])continue;
                int yb=FIT_START_Y+ib*FIT_STEP_Y;
                int dy=yb-ya, dx=rx[ib]-rx[ia];
                if(dy<16 || magnitude_i(dx)*64>80*dy)continue;
                int score=0, inliers=0;
                for(int k=0;k<FIT_N;k++){
                    if(!rw[k])continue;
                    int yk=FIT_START_Y+k*FIT_STEP_Y;
                    int pred=rx[ia]+dx*(yk-ya)/dy;
                    if(magnitude_i(rx[k]-pred)<=4){
                        score+=rw[k];
                        inliers++;
                    }
                }
                if(score>best_score){
                    best_score=score;best_ia=ia;best_ib=ib;best_inliers=inliers;
                }
            }
        }
    }
    if(best_ia<0 || best_score<21 || best_inliers<8)return 0;

    int ya=FIT_START_Y+best_ia*FIT_STEP_Y, yb=FIT_START_Y+best_ib*FIT_STEP_Y;
    int dy=yb-ya, dx=rx[best_ib]-rx[best_ia];
    long long sw=0, sy=0, sx=0, syy=0, syx=0;
    int min_inlier_y=HEIGHT, max_inlier_y=-1, clean_inliers=0, far_clean_inl=0, near_clean_inl=0;
    for(int k=0;k<FIT_N;k++){
        if(!rw[k])continue;
        int yk=FIT_START_Y+k*FIT_STEP_Y;
        int pred=rx[best_ia]+dx*(yk-ya)/dy;
        if(magnitude_i(rx[k]-pred)<=4){
            long long w=rw[k];
            sw+=w; sy+=w*yk; sx+=w*rx[k];
            syy+=w*yk*yk; syx+=w*yk*rx[k];
            if(yk<min_inlier_y)min_inlier_y=yk;
            if(yk>max_inlier_y)max_inlier_y=yk;
            if(rw[k]>=2)clean_inliers++;
            if(yk<=56 && rw[k]>=3)far_clean_inl++;
            if(yk>=70 && rw[k]>=2)near_clean_inl++;
        }
    }
    /* 要求至少 4 个干净导线内点，且内点纵跨 >= 24 行，避免把孤立元件短边拟合为中线 */
    if(!sw || clean_inliers<4 || max_inlier_y-min_inlier_y<24)return 0;

    long long denom=sw*syy-sy*sy;
    int nx, fx;
    if(denom>0){
        /* 计算 x(y) = mean_x + num/denom * (y - mean_y) */
        long long num=sw*syx-sy*sx;
        nx=(int)((sx+(num*(98*sw-sy))/denom)/sw);
        fx=(int)((sx+(num*(58*sw-sy))/denom)/sw);
    }else{
        nx=fx=(int)(sx/sw);
    }
    *near_x=bound(nx,2,WIDTH-3);
    *far_x=bound(fx,2,WIDTH-3);
    if(support_out)*support_out=bound(best_inliers*2,0,61);
    return (far_clean_inl>=2 && near_clean_inl>=2)?2:1;
}

int vision_fit_centerline(const Pixel *im,const int thresh[3],
                          int *near_x,int *far_x,int *support_out,
                          void (*service)(void)){
    return vision_fit_centerline_opts(im,thresh,0,near_x,far_x,support_out,service);
}

/* ==================== 通用四方向路口与臂延伸检测 ==================== */

/* 检查垂直线段 x=col, y=[y0..y1] 上是否存在 1 条有效窄引导线（并返回命中行 y） */
static int probe_vert_arm(const Pixel *im,int col,int y0,int y1,int t,int *hit_y){
    if(col<1 || col>=WIDTH-1)return 0;
    y0=bound(y0,1,HEIGHT-2);
    y1=bound(y1,1,HEIGHT-2);
    int max_h=(y1>=72)?26:22;
    int runs=0, cur=0, best_y=-1;
    for(int y=y0;y<=y1;y++){
        if(im[y*WIDTH+col]>=t){
            cur++;
        }else if(cur){
            if(cur>=2 && cur<=max_h){runs++;best_y=y-1-cur/2;}
            cur=0;
        }
    }
    if(cur>=2 && cur<=max_h){runs++;best_y=y1-cur/2;}
    if(runs==1){
        if(hit_y)*hit_y=best_y;
        return 1;
    }
    return 0;
}

/* 检查水平线段 y=row, x=[x0..x1] 上是否存在 1 条有效窄引导线 */
static int probe_horiz_arm(const Pixel *im,int row,int x0,int x1,int t){
    if(row<1 || row>=HEIGHT-1)return 0;
    x0=bound(x0,1,WIDTH-2);
    x1=bound(x1,1,WIDTH-2);
    const Pixel *r=im+row*WIDTH;
    int runs=0, cur=0;
    for(int x=x0;x<=x1;x++){
        if(r[x]>=t)cur++;
        else if(cur){
            if(cur>=2 && cur<=22)runs++;
            cur=0;
        }
    }
    if(cur>=2 && cur<=22)runs++;
    return runs==1;
}

/* 检查上框外连续 8 行。裁切、低对比度和杂线均保留为未知。 */
static int box_top_empty(const Pixel *im,int x,int y,int rx,const int th[3]);

static int forward_port_clear(const Pixel *im,int top,int left,int right,const int thresh[3]){
    if(top<10 || left<=1 || right>=WIDTH-2)return 0;
    return box_top_empty(im,(left+right)/2,top,(right-left)/2,thresh);
}

/* 空心闭合元件（灯泡/空心电阻）检测：在候选行 cy 下方多行检查是否出现“跨轴分离、中间有暗隙”的双侧壁轮廓 */
static int is_hollow_ring_below(const Pixel *im,int cx,int cy,const int thresh[3]){
    int outer_rx=vision_component_outer_rx(cy);
    int left_bound=bound(cx-outer_rx,1,WIDTH-2);
    int right_bound=bound(cx+outer_rx,1,WIDTH-2);
    int hollow_rows=0;
    for(int dy=8;dy<=24;dy+=4){
        int y=cy+dy;
        if(y>=HEIGHT-2)break;
        const Pixel *row=im+y*WIDTH;
        int t=vision_row_threshold(thresh,y);
        int max_span=vision_max_component_span(y)+10;
        int min_lx=WIDTH, max_rx=-1, runs=0, in_run=0;
        for(int x=left_bound;x<=right_bound;x++){
            if(row[x]>=t){
                if(!in_run){runs++;in_run=1;}
                if(x<min_lx)min_lx=x;
                if(x>max_rx)max_rx=x;
            }else{
                in_run=0;
            }
        }
        int span=max_rx-min_lx+1;
        if(runs>=2 && min_lx<cx-5 && max_rx>cx+5 && span>=18 && span<=max_span){
            hollow_rows++;
        }
    }
    return hollow_rows>=2;
}

/* 连续窄臂外延追踪：自内框边界 edge_x 向外小步追踪，支持近景透视斜支路并验证必须穿出元件外包范围或直达图像边缘 */
static int trace_branch_arm(const Pixel *im,int cand_x,int edge_x,int arm_y,int dir,int min_outer_dx,
                            const int thresh[3]){
    int hits=0, misses=0, cur_y=arm_y, slope_y=0;
    for(int step=1;step<=32;step++){
        int x=bound(edge_x+dir*(step*3),2,WIDTH-3);
        if(dir*(x-edge_x)<=0)return 0;
        int at_edge=x==2 || x==WIDTH-3;
        int dy_lim=(cur_y>=72)?5:4;
        int max_h=(cur_y>=72)?26:22;
        int pred_y=bound(cur_y+slope_y,2,HEIGHT-3);
        int found=0, best_y=cur_y;
        int t=vision_row_threshold(thresh,pred_y);
        for(int off=0;off<=dy_lim && !found;off++){
            for(int s=-1;s<=1;s+=2){
                if(off==0 && s>0)break;
                int yy=pred_y+s*off;
                if(yy<2 || yy>=HEIGHT-2)continue;
                if(im[yy*WIDTH+x]>=t){
                    int u=yy,dn=yy;
                    while(u>0 && im[(u-1)*WIDTH+x]>=t)u--;
                    while(dn+1<HEIGHT && im[(dn+1)*WIDTH+x]>=t)dn++;
                    int h=dn-u+1;
                    if(h>=2 && h<=max_h){
                        best_y=(u+dn)/2;
                        found=1;
                        break;
                    }
                }
            }
        }
        if(found){
            slope_y=bound(best_y-cur_y,-4,4);
            cur_y=best_y;
            hits++;
            misses=0;
            /* 抵达边缘也必须实测到线，预测点跑出视野不能作为支路证据。 */
            if(magnitude_i(x-cand_x)>=min_outer_dx && hits>=2)return 1;
            if(at_edge && hits>=2 && magnitude_i(x-cand_x)>=min_outer_dx-4)return 1;
        }else if(++misses>=2){
            break;
        }
        if(at_edge)break;
    }
    return 0;
}

JunctionView vision_detect_junction(const Pixel *im,const RouteView *v,void (*service)(void)){
    int thresh[3];
    vision_band_thresholds(im,thresh);
    return vision_junction_thresholds(im, v, thresh, 24, service);
}

typedef struct {
    int y_bot;
    int cx;
    int max_l;
    int max_r;
} JunctionCand;

/* A sloping branch can be only a few pixels wide on every horizontal
 * scanline. Trace its narrow stripe across columns from the trunk, then
 * require evidence outside the printed-component envelope. */
static int diagonal_arm(const Pixel *im, int cx, int y, int dir, const int thresholds[3])
{
    int at = y, slope = 0, hits = 0;
    int width = vision_expected_width(y);
    int extent = vision_max_component_span(y)/2 + width + 3;
    for (int dx = width + 3; dx < WIDTH; dx += 3) {
        int x = cx + dir*dx;
        if (x < 1 || x >= WIDTH-1) return dx >= extent && hits >= 4;
        int predicted = at + slope;
        int nearest = -1;
        for (int off = 0; off <= 5 && nearest < 0; ++off) {
            for (int sign = -1; sign <= 1; sign += 2) {
                int yy = predicted + sign*off;
                if (yy < 2 || yy > HEIGHT-3) continue;
                int t = vision_row_threshold(thresholds,yy);
                if (im[yy*WIDTH+x] < t) continue;
                int lo=yy, hi=yy;
                while (lo>0 && yy-lo<=16 && im[(lo-1)*WIDTH+x]>=t) --lo;
                while (hi<HEIGHT-1 && hi-yy<=16 && im[(hi+1)*WIDTH+x]>=t) ++hi;
                int thick=hi-lo+1;
                if (thick >= 1 && thick <= width+5 && magnitude_i((hi+lo)/2-predicted)<=6) {
                    nearest=(hi+lo)/2;
                    break;
                }
            }
        }
        if (nearest < 0) return 0;
        slope=bound(nearest-at,-4,4);
        at=nearest;
        ++hits;

    }
    return 0;
}

static JunctionView diagonal_junction(const Pixel *im,int near_x,int far_x,
                                      const int thresh[3],int far_row)
{
    JunctionView result={.cx=-1,.cy=-1};
    for (int y=88; y>=far_row; y-=2) {
        int cx=far_x+(near_x-far_x)*(y-58)/40;
        if (cx<8 || cx>=WIDTH-8) continue;
        if (!vision_stripe(im+y*WIDTH,cx,vision_row_threshold(thresh,y))) continue;
        int side=0;
        if (diagonal_arm(im,cx,y,-1,thresh)) side|=PORT_LEFT;
        if (diagonal_arm(im,cx,y, 1,thresh)) side|=PORT_RIGHT;
        if (!side) continue;
        int rx=vision_box_rx(y), ry=vision_box_ry(y);
        if (!probe_horiz_arm(im,y+ry,cx-rx,cx+rx,vision_row_threshold(thresh,y+ry))) continue;
        result.detected=1;
        result.cx=cx;
        result.cy=y;
        result.ports=side|PORT_DOWN;
        if (probe_horiz_arm(im,y-ry,cx-rx,cx+rx,vision_row_threshold(thresh,y-ry)))
            result.ports|=PORT_UP;
        else result.clear_ports=forward_port_clear(im,y-ry,cx-rx,cx+rx,thresh);
        result.confidence=80;
        return result;
    }
    return result;
}

/* A broken T can have a printed component exactly where the three legs meet.
 * Match the outer portions of both side stripes on one projected line, and
 * require a narrow incoming stem below. A capacitor plate alone is too short. */
static JunctionView broken_tee(const Pixel *im,int near_x,int far_x,const int th[3],int far_row)
{
    JunctionView none={.cx=-1,.cy=-1};
    for (int y=80; y>=far_row; y-=2) {
        int x=far_x+(near_x-far_x)*(y-58)/40;
        if (x<19 || x>WIDTH-20) continue;
        int width=vision_expected_width(y);
        int stem_y=y+3*vision_box_ry(y);
        if (stem_y>=HEIGHT-2) continue;
        int stem_x=far_x+(near_x-far_x)*(stem_y-58)/40;
        if (!probe_horiz_arm(im,stem_y,stem_x-10,stem_x+10,vision_row_threshold(th,stem_y))) continue;
        for (int slope=-2;slope<=2;++slope) {
            int valid=1;
            for (int side=-1;side<=1 && valid;side+=2) {
                int checked=0,hits=0;
                for (int dx=4*width;dx<=46;dx+=3) {
                    int sx=x+side*dx, sy=y+side*dx*slope/8;
                    if (sx<1 || sx>=WIDTH-1 || sy<2 || sy>=HEIGHT-2) break;
                    int threshold=vision_row_threshold(th,sy);
                    int bright=0;
                    for (int k=-2;k<=2;++k) bright |= im[(sy+k)*WIDTH+sx]>=threshold;
                    ++checked; hits+=bright;
                }
                valid=checked>=3 && hits+1>=checked;
            }
            if (!valid) continue;
            int rx=vision_box_rx(y), top=y-vision_box_ry(y);
            int clear=forward_port_clear(im,top,x-rx,x+rx,th);
            if (!clear) continue;
            JunctionView j={.detected=1,.cx=x,.cy=y,.ports=PORT_DOWN|PORT_LEFT|PORT_RIGHT,
                            .clear_ports=clear,.confidence=90};
            return j;
        }
    }
    return none;
}

/* A side road can enter a printed component at its outer terminal. Project the
 * thin stripe from the image margin across the symbol to the through road. */
static JunctionView side_terminal(const Pixel *im, int near_x, int far_x,
                                  const int th[3], int far_row)
{
    JunctionView none = {.cx = -1, .cy = -1};
    for (int y = 88; y >= far_row; y -= 2) {
        int cx = far_x + (near_x-far_x)*(y-58)/40;
        int dy = 2*vision_box_ry(y);
        if (cx < 10 || cx >= WIDTH-10 || y-dy < 1 || y+dy >= HEIGHT-1) continue;
        int ports = PORT_DOWN | PORT_UP;
        for (int side = -1; side <= 1; side += 2) {
            int start = vision_component_outer_rx(y);
            int edge = side < 0 ? cx-2 : WIDTH-3-cx;
            if (edge-start < 10) continue;
            for (int slope = -4; slope <= 4; ++slope) {
                int hits = 0, samples = 0;
                for (int d = start; d <= edge; d += 3) {
                    int x = cx+side*d;
                    int sy = y + slope*side*d/8;
                    if (sy < 3 || sy >= HEIGHT-3) break;
                    int t = vision_row_threshold(th,sy);
                    int lit = 0;
                    for (int k = -2; k <= 2; ++k) lit |= im[(sy+k)*WIDTH+x] >= t;
                    if (!lit) break;
                    ++samples;
                    hits += im[sy*WIDTH+x] >= t;
                }
                if (samples < (edge-start)/3+1 || hits*3 < 2*samples) continue;
                ports |= side < 0 ? PORT_LEFT : PORT_RIGHT;
                break;
            }
        }
        if (ports == (PORT_DOWN|PORT_UP)) continue;
        int supports = 0;
        for (int side=-1; side<=1; side+=2) {
            int sy = y + side*dy;
            int x = far_x + (near_x-far_x)*(sy-58)/40;
            int left = 0, right = 0;
            int width = vision_width_at(im,sy,x,vision_row_threshold(th,sy),&left,&right);
            supports += width >= 2 && width <= vision_max_line_width(sy);
        }
        if (supports == 2)
            return (JunctionView){.detected=1,.cx=cx,.cy=y,.ports=ports,.confidence=85};
        int sy = y + dy, stem_x = far_x + (near_x-far_x)*(sy-58)/40;
        int left, right;
        int width = vision_width_at(im,sy,stem_x,vision_row_threshold(th,sy),&left,&right);
        int rx = vision_box_rx(y);
        if (width >= 2 && width <= vision_max_line_width(sy) &&
            forward_port_clear(im,y-vision_box_ry(y),cx-rx,cx+rx,th)) {
            return (JunctionView){.detected=1,.cx=cx,.cy=y,.ports=ports & ~PORT_UP,
                                  .clear_ports=PORT_UP,.confidence=85};
        }
    }
    return none;
}

/* Locate the intersection at the extrapolated far arm, not at a nearby bar
 * which happens to join it by a bent path within a component. */
static int outer_ray(const Pixel *im,int x,int y,int dir,const int th[3])
{
    int width=vision_expected_width(y);
    for (int k=-8;k<=8;++k) {
        int hits=0, seen=0;
        for (int dx=3*width+3;dx<=52;dx+=4) {
            int sx=x+dir*dx, sy=y+k*dx/8;
            if (sx<1 || sx>=WIDTH-1 || sy<2 || sy>=HEIGHT-2) break;
            int t=vision_row_threshold(th,sy), bright=0;
            for (int off=-2;off<=2;++off) bright |= im[(sy+off)*WIDTH+sx]>=t;
            hits+=bright;
            ++seen;
        }
        if (seen>=4 && hits+1>=seen) return 1;
    }
    return 0;
}

static JunctionView verify_intersection(JunctionView j,const Pixel *im,const int th[3])
{
    if (!j.detected) return j;
    if ((j.ports&PORT_LEFT) && !outer_ray(im,j.cx,j.cy,-1,th)) j.ports &= ~PORT_LEFT;
    if ((j.ports&PORT_RIGHT) && !outer_ray(im,j.cx,j.cy,1,th)) j.ports &= ~PORT_RIGHT;
    j.detected=(j.ports&(PORT_LEFT|PORT_RIGHT))!=0;
    return j;
}

/* An outgoing stripe can be interrupted by a component immediately after an
 * L. Start at the observed end of a narrow stem, then look across a bounded
 * gap for a second narrow stretch along the same outgoing ray. */
static JunctionView interrupted_elbow(const Pixel *im, int near_x, int far_x,
                                      const int th[3], int far_row)
{
    JunctionView none = {.cx=-1,.cy=-1};
    for (int y=86; y>=far_row && y>=16; y-=2) {
        int t=vision_row_threshold(th,y), w=vision_expected_width(y);
        int predicted=far_x+(near_x-far_x)*(y-58)/40;
        int low=bound(predicted-24,3,WIDTH-4), high=bound(predicted+24,3,WIDTH-4);
        for (int x=low; x<=high; x+=2) {
            if (im[y*WIDTH+x]<t || im[(y-7)*WIDTH+x]>=vision_row_threshold(th,y-7)) continue;
            int stem=1;
            for (int k=6; k<=18 && stem; k+=6) {
                int a,b,sy=y+k;
                int size=vision_width_at(im,sy,x,vision_row_threshold(th,sy),&a,&b);
                stem=size>=2 && size<=vision_max_line_width(sy);
            }
            if (!stem || !forward_port_clear(im,y-6,x-w-2,x+w+2,th)) continue;
            for (int side=-1; side<=1; side+=2) {
                int extent=side<0?x-2:WIDTH-3-x;
                if (extent<7*w) continue;
                for (int slope=-2; slope<=2; ++slope) {
                    int inner=0,outer=0,miss=0,max_gap=0;
                    for (int d=w; d<=extent; d+=2) {
                        int sy=y+side*d*slope/16, sx=x+side*d;
                        int lit=0;
                        for (int k=-1;k<=1;++k) lit |= im[(sy+k)*WIDTH+sx]>=vision_row_threshold(th,sy);
                        if (lit) {
                            inner+=d<=4*w;
                            outer+=d>=6*w;
                            miss=0;
                        } else {
                            miss+=2;
                            if (miss>max_gap) max_gap=miss;
                        }
                    }
                    if (inner<w || outer<3 || miss>4 || max_gap>4*w) continue;
                    int port=side<0?PORT_LEFT:PORT_RIGHT;
                    return (JunctionView){.detected=1,.cx=x,.cy=y,.ports=PORT_DOWN|port,
                                          .clear_ports=PORT_UP,.confidence=80};
                }
            }
        }
    }
    return none;
}

/* Start on the incoming stripe, follow its two edges, and look for a jump
 * of either edge. This also works when the far and near portions cannot be
 * fitted to one straight line. The box is centred on the measured arm. */
static int stripe_run(const Pixel *im,int y,int guess,int reach,int cut,int *lo,int *hi)
{
    if(cut>=256)return 0;
    const Pixel *row=im+y*WIDTH;
    for(int d=0;d<=reach;d++){
        for(int side=-1;side<=1;side+=2){
            if(!d && side==1)continue;
            int x=guess+d*side;
            if(x<1 || x>=WIDTH-1 || row[x]<cut)continue;
            int l=x,r=x;
            while(l>0 && row[l-1]>=cut)--l;
            while(r<WIDTH-1 && row[r+1]>=cut)++r;
            if(r-l+1<2)continue;
            *lo=l;*hi=r;return 1;
        }
    }
    return 0;
}

static int forward_path(const Pixel *im,int x,int y,int radius,const int th[3])
{
    int center=x;
    for(int i=0;i<3;i++){
        int row=y-radius-i*4;
        if(row<1)return 0;
        int l,r;
        if(!stripe_run(im,row,center,i?4:radius,vision_row_threshold(th,row),&l,&r) ||
           r-l+1>vision_max_line_width(row))return 0;
        center=(l+r)/2;
    }
    return 1;
}

/* A widened section may hide the outgoing stem at the top of the box.
 * Follow its axis through the widening and require three narrow cross-sections
 * beyond it. A disconnected bright island cannot establish a through road. */
static int forward_after_widening(const Pixel *im,int x,int cy,const int th[3])
{
    int min_row=bound(cy-vision_max_component_span(cy),1,HEIGHT-2);
    int consecutive=0, gap=0, wide=0;
    for(int y=cy-3;y>=min_row;y-=2){
        int left,right;
        if(!stripe_run(im,y,x,4,vision_row_threshold(th,y),&left,&right)){
            if(++gap>1)return 0;
            consecutive=0;continue;
        }
        gap=0;
        int span=right-left+1;
        if(span>vision_expected_width(y)+2){
            if(x<left-1 || x>right+1 || span>vision_max_component_span(y))return 0;
            wide=1;consecutive=0;continue;
        }
        x=(left+right)/2;
        if(++consecutive>=3 && wide)return 1;
    }
    return 0;
}

/* A diagonal glare streak can have one sharp edge. A road crossing each
 * outer column has two edges with darker pavement immediately beyond both. */
static int narrow_outer_arm(const Pixel *im,int x,int cy,int side,const int th[3],int clipped)
{
    int w=vision_expected_width(cy),previous=cy, hits=0;
    int first=vision_box_rx(cy);
    if(clipped){
        /* Keep three distinct cross-sections, ending at the last usable column.
         * A short bar confined to the component envelope cannot qualify. */
        int edge=side<0 ? x-1 : WIDTH-2-x;
        int component_radius=(w*COMPONENT_MAX_SIZE_MM+2*TRACK_LINE_WIDTH_MM-1)/(2*TRACK_LINE_WIDTH_MM);
        if(edge<component_radius || edge>=first+8)return 0;
        first=edge-8;
    }
    for(int dx=first;dx<WIDTH;dx+=4){
        int col=x+side*dx;
        if(col<1 || col>=WIDTH-1)break;
        int y;
        if(!probe_vert_arm(im,col,previous-2*w-5,previous+2*w+5,vision_row_threshold(th,previous),&y))break;
        int top=y,bottom=y,cut=vision_row_threshold(th,y);
        while(top>1 && im[(top-1)*WIDTH+col]>=cut)--top;
        while(bottom<HEIGHT-2 && im[(bottom+1)*WIDTH+col]>=cut)++bottom;
        if(top<3 || bottom>HEIGHT-4 || bottom-top+1>w+3)break;
        int center=im[y*WIDTH+col];
        if(center-im[(top-2)*WIDTH+col]<30 || center-im[(bottom+2)*WIDTH+col]<30)break;
        previous=y;
        if(++hits>=3)return 1;
    }
    return 0;
}

/* A single hot pixel is not a stripe. Several occupied rows without a
 * connected path remain unknown, including featureless saturated patches. */
static int box_top_empty(const Pixel *im,int x,int y,int rx,const int th[3])
{
    if(y<10 || x-rx<1 || x+rx>=WIDTH-1)return 0;
    int occupied=0;
    for(int row=y-9;row<=y;row++){
        int cut=vision_row_threshold(th,row);
        if(cut>=256)return 0;
        int length=0;
        for(int col=x-rx;col<=x+rx;col++){
            length=im[row*WIDTH+col]>=cut ? length+1 : 0;
            if(length>=vision_min_line_width(row)){
                if(magnitude_i(col-x)<=vision_expected_width(row))return 0;
                ++occupied;break;
            }
        }
    }
    return occupied<=2 ? PORT_UP : 0;
}

static JunctionView contour_junction(const Pixel *im,int guess,int far_row,const int th[3],void (*service)(void))
{
    JunctionView none={.cx=-1,.cy=-1};
    int x=guess>=1 && guess<WIDTH-1 ? guess : WIDTH/2, support=0;
    for(int y=HEIGHT-2;y>=far_row;y-=2){
        if(service && (y&7)==0)service();
        int width=vision_expected_width(y), left,right;
        int reach=support ? width : WIDTH;
        if(!stripe_run(im,y,x,reach,vision_row_threshold(th,y),&left,&right)){
            support=0;continue;
        }
        int span=right-left+1;
        if(span<=vision_max_line_width(y)){
            x=(left+right)/2;
            if(support<4)++support;
            continue;
        }
        if(support<3)continue;
        int rx=vision_box_rx(y), ry=vision_box_ry(y);
        int ports=PORT_DOWN, rows=0, sum=0, clipped_ports=0;
        for(int side=-1;side<=1;side+=2){
            int extent=side<0 ? x-left : right-x;
            if(extent<width+2)continue;
            int col=x+side*rx, hit;
            if(!probe_vert_arm(im,col,bound(y-ry,1,HEIGHT-2),bound(y+ry,1,HEIGHT-2),
                               vision_row_threshold(th,y),&hit))continue;
            if(extent<rx || !outer_ray(im,x,hit,side,th)){
                if(diagonal_arm(im,x,y,side,th) && narrow_outer_arm(im,x,hit,side,th,0))
                    hit=y;
                else if(narrow_outer_arm(im,x,hit,side,th,1))
                    clipped_ports |= side<0 ? PORT_LEFT : PORT_RIGHT;
                else continue;
            }
            ports |= side<0 ? PORT_LEFT : PORT_RIGHT;
            ++rows;sum+=hit;
        }
        if(!rows)continue;
        int cy=sum/rows;
        int bottom=bound(cy+ry,1,HEIGHT-2);
        if(bottom<=cy+2 || !probe_horiz_arm(im,bottom,bound(x-rx,1,WIDTH-2),
                                            bound(x+rx,1,WIDTH-2),vision_row_threshold(th,bottom)))continue;
        int clear=0;
        int up=forward_path(im,x,cy,ry,th);
        if(!up && forward_after_widening(im,x,cy,th)){
            up=(!(ports&PORT_LEFT) || (clipped_ports&PORT_LEFT) || narrow_outer_arm(im,x,cy,-1,th,0)) &&
               (!(ports&PORT_RIGHT) || (clipped_ports&PORT_RIGHT) || narrow_outer_arm(im,x,cy,1,th,0));
        }
        if(clipped_ports && !up)continue;
        if(up)ports|=PORT_UP;
        else clear=box_top_empty(im,x,cy-ry,rx,th);
        if(!(ports&PORT_UP) && !clear)continue;
        return (JunctionView){.detected=1,.cx=x,.cy=cy,.ports=ports,.clear_ports=clear,
                              .arm_left=x-left,.arm_right=right-x,.confidence=90};
    }
    return none;
}

static JunctionView detect_junction(const Pixel *im,const RouteView *v,const int thresh[3],int far_row,
                                        void (*service)(void)){
    JunctionView jv={.cx=-1,.cy=-1};
    if(thresh[1]>=256 && thresh[2]>=256)return jv;

    JunctionView contour=contour_junction(im,v->near_x,far_row,thresh,service);
    if(contour.detected)return contour;
    int near_x=v->near_x, far_x=v->far_x;
    if(!v->valid){
        if(!vision_fit_centerline(im,thresh,&near_x,&far_x,0,service))return jv;
    }

    JunctionView broken=broken_tee(im,near_x,far_x,thresh,far_row);
    if (broken.detected) return broken;

    /* 沿引导线轴线自近向远枚举最多 4 个分离的横向出臂突增候选，防止近处元件截断前方真弯 */
    JunctionCand cands[4];
    int cand_count=0, in_band=0;
    for(int y=96;y>=far_row;y-=2){
        if(service && (y&7)==0)service();
        int cx=bound(far_x+(near_x-far_x)*(y-58)/40,6,WIDTH-7);
        int t=vision_row_threshold(thresh,y);
        int l=0,r=0,w=vision_width_at(im,y,cx,t,&l,&r);
        if(w>=12 && (l>=18 || r>=18)){
            if(!in_band){
                if(cand_count<4){
                    cands[cand_count].y_bot=y;
                    cands[cand_count].cx=cx;
                    cands[cand_count].max_l=l;
                    cands[cand_count].max_r=r;
                    cand_count++;
                    in_band=1;
                }else{
                    break;
                }
            }else{
                JunctionCand *cur=&cands[cand_count-1];
                if(l>cur->max_l)cur->max_l=l;
                if(r>cur->max_r)cur->max_r=r;
            }
        }else if(in_band && w>=2 && w<12){
            in_band=0;
        }else if(w<2){
            in_band=0;
        }
    }


    for(int ci=0;ci<cand_count;ci++){
        int cand_y=cands[ci].y_bot;
        int cand_x=cands[ci].cx;
        int max_l=cands[ci].max_l;
        int max_r=cands[ci].max_r;

        /* 跳过下方呈现“跨轴镂空双边”的闭合圆弧元件（如灯泡），继续检查前方真正弯口 */
        if(is_hollow_ring_below(im,cand_x,cand_y,thresh))continue;

        /* 二极管附近不再一刀切否决，改为要求侧臂必须明确穿透元件外包尺度或直达视野边缘 */
        int near_diode=(v->diode_y>=0 && magnitude_i(v->diode_y-cand_y)<=18);
        int rx=vision_box_rx(cand_y), ry=vision_box_ry(cand_y);
        int outer_rx=vision_component_outer_rx(cand_y);
        int min_outer_dx=near_diode ? outer_rx : (rx+10);
        int bx0=bound(cand_x-rx,1,WIDTH-2), bx1=bound(cand_x+rx,1,WIDTH-2);
        int by0=bound(cand_y-ry,1,HEIGHT-2), by1=bound(cand_y+ry,1,HEIGHT-2);

        int ports=0;
        if(by1<HEIGHT-2 && probe_horiz_arm(im,by1,bx0,bx1,vision_row_threshold(thresh,by1)))ports|=PORT_DOWN;
        if(by0>1 && probe_horiz_arm(im,by0,bx0,bx1,vision_row_threshold(thresh,by0)))ports|=PORT_UP;

        int ly=cand_y, ry_hit=cand_y;
        int left_req=near_diode ? 18 : 16;
        int right_req=near_diode ? 18 : 16;
        if(max_l>=left_req && probe_vert_arm(im,bx0,by0,by1,vision_row_threshold(thresh,cand_y),&ly)){
            if(trace_branch_arm(im,cand_x,bx0,ly,-1,min_outer_dx,thresh))ports|=PORT_LEFT;
        }
        if(max_r>=right_req && probe_vert_arm(im,bx1,by0,by1,vision_row_threshold(thresh,cand_y),&ry_hit)){
            if(trace_branch_arm(im,cand_x,bx1,ry_hit,1,min_outer_dx,thresh))ports|=PORT_RIGHT;
        }

        if(!(ports & (PORT_LEFT | PORT_RIGHT)))continue;
        jv.detected=1;
        jv.cx=cand_x;
        jv.cy=cand_y;
        jv.ports=ports;
        jv.clear_ports=(ports&PORT_UP)?0:forward_port_clear(im,by0,bx0,bx1,thresh);
        jv.arm_left=max_l;
        jv.arm_right=max_r;
        jv.confidence=((ports&PORT_DOWN)?25:0)+((ports&PORT_UP)?25:0)+
                      ((ports&(PORT_LEFT|PORT_RIGHT))?50:0);
        jv=verify_intersection(jv,im,thresh);
        if (jv.detected) return jv;
    }
    jv = verify_intersection(diagonal_junction(im,near_x,far_x,thresh,far_row),im,thresh);
    if (jv.detected) return jv;
    jv = side_terminal(im,near_x,far_x,thresh,far_row);
    if (jv.detected) return jv;
    return interrupted_elbow(im,near_x,far_x,thresh,far_row);
}

JunctionView vision_junction_thresholds(const Pixel *im,const RouteView *v,const int thresh[3],int far_row,
                                        void (*service)(void)){
    return detect_junction(im,v,thresh,far_row,service);
}

/* ==================== 单帧主视觉提取 ==================== */

RouteView route_view_guided(const Pixel *im,int far_only,void (*service)(void)){
    int thresh[3];
    int t = vision_frame_thresholds(im, thresh);
    return vision_route_thresholds(im, far_only, thresh, t, service);
}

RouteView vision_route_thresholds(const Pixel *im,int far_only,const int thresh[3],int t,
                                  void (*service)(void)){
    RouteView v={0,48,48,-1,-1,-1,0,0};
    v.threshold=t;
    int last_row=HEIGHT+16;
    int x=STRAIGHT_CENTRE_X, nx=0,nn=0,fx=0,fn=0,upper_x=0,upper_n=0;
    int centre[HEIGHT];

    /* 阶段 1：自底向上逐行搜索连续白线中心（收紧行宽上限防止灯泡圆弧拉偏，兼容 2..4 段对称空心轴） */
    for(int y=119;y>=0;y--){
        if(service && (y&7)==0)service();
        const Pixel *row=im+y*WIDTH;
        int rt=vision_row_threshold(thresh,y);
        if(rt>=256)rt=t;
        int max_w=vision_max_line_width(y);
        if(max_w>17)max_w=17;
        if(y<40 && max_w>12)max_w=12;
        int best=-1,cost=999,first=WIDTH,last=-1,runs=0,first_width=0,last_width=0;
        for(int j=1;j<WIDTH-1;){
            if(!vision_stripe(row,j,rt)){j++;continue;}
            int left=j;while(j<WIDTH && vision_stripe(row,j,rt))j++;
            int width=j-left, c=(left+j-1)/2, delta=magnitude_i(x-c);
            if(width>=2){
                if(!runs){first=left;first_width=width;}
                runs++;last=j-1;last_width=width;
            }
            /* 有效窄引导线：不贴图像左右边界、宽度在严格上限内、相对上一行跳变在容限内 */
            if(left<=1 || j>=WIDTH-1 || width<2 || width>max_w || (last_row-y<=6 && delta>12))continue;
            if(delta<cost){cost=delta;best=c;}
        }
        /* 若出现 2~4 条对称白段且跨度在元件最大跨度内、前方存在窄茎，则视为空心元件左右侧翼并取其轴线 */
        int span=last-first+1,axis=(first+last)/2;
        if(runs>=2 && runs<=4 && first>1 && last<WIDTH-2 && span>=20 && span<=vision_max_component_span(y) &&
           magnitude_i(first_width-last_width)<=6 &&
           magnitude_i(axis-x)<=11 && stem_ahead(im,y,axis,rt))best=axis;
        if(best>=0){
            last_row=y;
            x=best;
            if(y>=88 && y<=109){nx+=x;nn++;}       /* 近端统计带 */
            if(y>=48 && y<=70){fx+=x;fn++;}        /* 远端统计带 */
            if(y>=12 && y<=40){upper_x+=x;upper_n++;} /* 顶区延伸带 */
            if(y>=50 && y<=110)v.support++;
        }
        centre[y]=x;
    }

    /* 阶段 2：近端采样点不足 (nn<7) 时的近距离左臂检查 + Far-to-Near 全局拟合兜底 */
    if(nn<7){
        int close_arm=0;
        if(fn<5 && upper_n<15 && v.support<12){
            /* 近距离左弯水平臂已铺满近端且来向竖线已出视野时，仅写入 elbow_y 作为辅助证据（保持 valid=0） */
            for(int y=100;y<=116;y+=4){
                int l,r;
                vision_width_at(im,y,32,t,&l,&r);
                const Pixel *next=im+(y+2)*WIDTH;
                if(l>=30 && r>=6 && r<=32 && !vision_stripe(im+(y-16)*WIDTH,32,t) &&
                   vision_stripe(next,8,t) && vision_stripe(next,40,t) && !vision_stripe(next,70,t)){
                    v.elbow_y=y;close_arm=1;break;
                }
            }
        }
        int fit_nx=48, fit_fx=48, fit_sup=0;
        int fit_mode=vision_fit_centerline_opts(im,thresh,far_only,&fit_nx,&fit_fx,&fit_sup,service);
        if(fit_mode>=2 || (fit_mode && far_only)){
            v.near_x=fit_nx;v.far_x=fit_fx;v.support=fit_sup;v.valid=COMPONENT_STEM;
            return v;
        }
        /* 仅有单端支撑或宽印刷元件遮挡近端扫描带时，暂置 valid=2 并交由 vision_features 双场恢复进一步核对 */
        ExitStripe far=fit_exit_stripe(im,0,0,thresh,1);
        if(far.far_support>=24){
            v.near_x=bound(far.near_x,0,WIDTH-1);v.far_x=bound(far.far_x,0,WIDTH-1);
            v.support=far.far_support;v.valid=COMPONENT_STEM;
            return v;
        }
        if(!close_arm && fn>=15 && v.support>=23){
            v.near_x=v.far_x=fx/fn;v.valid=2;
        }
        return v;
    }

    v.near_x=nx/nn;v.far_x=fn>=5?fx/fn:v.near_x;
    v.valid=(v.support>=20);
    if(!v.valid && upper_n>=15){
        v.near_x=v.far_x=upper_x/upper_n;v.valid=2;
    }

    /* 阶段 3：沿跟踪中心扫描左侧横臂（拐角候选）与二极管填充三角形 */
    for(int y=109;y>=16;y--){
        if(service && (y&7)==0)service();
        int l,r;int w=vision_width_at(im,y,centre[y],t,&l,&r);
        if(v.side_y<0 && l>20 && r<13){
            v.side_y=y;
            int ahead=0,beyond_box=0;
            for(int dy=7;dy<60;dy+=3){
                int yy=y-dy;if(yy<1)continue;
                /* 沿着拐角上方已跟踪的白线探测（兼容斜线直穿情况，不强制同列） */
                int probe=centre[yy],ll,rr;
                if(magnitude_i(probe-centre[y])<=14){
                    int ww=vision_width_at(im,yy,probe,t,&ll,&rr);
                    if(ww>=2 && ww<=16){ahead++;if(dy>=19)beyond_box++;}
                }
            }
            int elbow=ahead<=1;
            int cx=centre[y];
            /* 在主要拐角行段 (y=62..96) 利用 39×27 局部方盒核对上/右出线，消除局部噪点干扰 */
            if(y>=62 && y<=96 && cx>=19 && cx<WIDTH-19 && ahead<=3){
                const Pixel *top=im+(y-13)*WIDTH+cx-19;
                if(box_edge(top+26*WIDTH,1,39,t)==1 && box_edge(top,WIDTH,27,t)==1){
                    int up=box_edge(top,1,39,t),right=box_edge(top+38,WIDTH,27,t);
                    if(up==1 || right==1)elbow=0;
                    else if(up==0 && right==0 && !beyond_box)elbow=1;
                }
            }
            /* 顶出否定规则：若横臂上方一直到远端 ROI 仍存在连续封闭亮条纹，说明是直道岔口而非外圈拐角 */
            if(elbow && y>=36){
                int tx=cx,top_exit=1;
                for(int yy=y-8;yy>=8;yy-=4){
                    int c=centre[yy],wl,wr;
                    int ww=vision_width_at(im,yy,c,t,&wl,&wr);
                    if(ww<2 || ww>13 || c-wl<1 || c+wr>=WIDTH-1 || magnitude_i(c-tx)>4){
                        top_exit=0;break;
                    }
                    tx=c;
                }
                if(top_exit)elbow=0;
            }
            if(elbow)v.elbow_y=y;
        }
        /* 检测三角形二极管底横杠：向上间隔 gap 处必须仍对称宽于颈部，且颈部窄于两侧 2/3 */
        if(w<12 || l<5 || r<5 || w>60 || v.diode_y>=0)continue;
        for(int gap=5;gap<=27 && y-gap>=2;gap++){
            int l2,r2,l3,r3;
            int broad=vision_width_at(im,y-gap,centre[y],t,&l2,&r2);
            int neck=vision_width_at(im,y-gap/2,centre[y],t,&l3,&r3);
            if(l2>=4 && r2>=4 && broad>=12 && broad<60 && neck>=2 &&
               neck*3<broad*2 && neck*3<w*2){v.diode_y=y;break;}
        }
    }

    /* 阶段 4：直道/出弯锁定期间若远端失联(fn<5)、支撑散乱或开启 far_only，由 Far-to-Near RANSAC 接管主轴 */
    if(v.elbow_y<0 && (far_only || fn<5 || v.support<25 || magnitude_i(v.near_x-v.far_x)>14)){
        int fit_nx=v.near_x, fit_fx=v.far_x, fit_sup=0;
        int fit_mode=vision_fit_centerline_opts(im,thresh,far_only,&fit_nx,&fit_fx,&fit_sup,service);
        if(fit_mode && (far_only || fn<5 || fit_sup>v.support || magnitude_i(v.near_x-v.far_x)>14)){
            v.near_x=fit_nx;v.far_x=fit_fx;
            if(fit_sup>v.support)v.support=fit_sup;
            if(!v.valid)v.valid=(fit_mode>=2 || far_only)?COMPONENT_STEM:2;
        }
    }
    return v;
}

RouteView route_view_serviced(const Pixel *im,void (*service)(void)){
    return route_view_guided(im,0,service);
}

RouteView route_view(const Pixel *im){return route_view_guided(im,0,0);}
