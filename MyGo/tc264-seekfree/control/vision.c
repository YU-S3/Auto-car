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
    int global_t=vision_adaptive_cut(im);
    thresh[0]=band_cut(im,0,40,2);
    thresh[1]=band_cut(im,40,80,2);
    thresh[2]=band_cut(im,80,120,2);
    for(int b=0;b<3;b++){
        if(thresh[b]>=256)thresh[b]=global_t;
    }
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

enum { FIT_START_Y=10, FIT_END_Y=114, FIT_STEP_Y=2, FIT_N=(FIT_END_Y-FIT_START_Y)/FIT_STEP_Y+1 };

/* 扫描单行，利用期望线宽表与左右局部对比度提取干净引导线(权重3)或对称空心双边(权重1) */
static int classify_row_point(const Pixel *row,int y,int t,int *out_x){
    if(t>=256)return 0;
    int min_w=vision_min_line_width(y), max_w=vision_max_line_width(y);
    int max_span=vision_max_component_span(y);
    int runs=0, valid_runs=0, valid_x=-1;
    int first_l=WIDTH, last_r=-1, first_w=0, last_w=0, wide_found=0;

    for(int x=0;x<WIDTH;){
        if(row[x]<t){x++;continue;}
        int a=x++;
        while(x<WIDTH && row[x]>=t)x++;
        int w=x-a, c=(a+x-1)/2;
        if(w<2)continue;
        /* 局部对比度校验：防止蓝底渐亮反光伪影混入，要求中心比两侧背景亮 >= 14 */
        if(a>=2 && x<=WIDTH-2){
            int bg_l=row[a-2], bg_r=row[x+1];
            if((int)row[c]-bg_l<14 || (int)row[c]-bg_r<14)continue;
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
    /* 干净窄导线行（高置信权重 3） */
    if(valid_runs==1 && runs==1){
        *out_x=valid_x;
        return 3;
    }
    /* 对称空心元件（电阻/灯泡/电感）双侧翼：取对称轴中点并赋予低置信权重 1 */
    int span=last_r-first_l+1;
    if(runs>=2 && runs<=3 && first_l>1 && last_r<WIDTH-2 &&
       span>=14 && span<=max_span && magnitude_i(first_w-last_w)<=6){
        *out_x=(first_l+last_r)/2;
        return 1;
    }
    return 0;
}

/* 确定性整数 RANSAC + 加权最小二乘中线拟合：跨越电容/电池/电感/三极管干扰直连主轴 */
int vision_fit_centerline(const Pixel *im,const int thresh[3],
                          int *near_x,int *far_x,int *support_out,
                          void (*service)(void)){
    short rx[FIT_N];
    unsigned char rw[FIT_N];
    int total_weight=0, near_pts=0, far_pts=0;

    for(int i=0;i<FIT_N;i++){
        if(service && (i&7)==0)service();
        int y=FIT_START_Y+i*FIT_STEP_Y;
        int x=-1;
        int w=classify_row_point(im+y*WIDTH,y,vision_row_threshold(thresh,y),&x);
        rx[i]=(short)x;
        rw[i]=(unsigned char)w;
        total_weight+=w;
        if(w>0){
            if(y>=70)near_pts++;
            if(y<=50)far_pts++;
        }
    }
    if(total_weight<18 || (near_pts<2 && far_pts<2))return 0;

    int best_score=0, best_ia=-1, best_ib=-1, best_inliers=0;
    /* 先尝试跨上下半区采样（鲁棒跨越中部元器件），若单侧缺失则退化至同区长间距采样 */
    for(int pass=0;pass<2 && best_score<24;pass++){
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
    int min_inlier_y=HEIGHT, max_inlier_y=-1, clean_inliers=0;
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
            if(rw[k]>=3)clean_inliers++;
        }
    }
    /* 要求至少 4 个干净导线内点，且内点纵跨 >= 24 行，避免把孤立元件短边拟合为中线 */
    if(!sw || clean_inliers<4 || max_inlier_y-min_inlier_y<24)return 0;

    long long denom=sw*syy-sy*sy;
    int nx, fx;
    if(denom>0){
        /* 计算 x(y) = mean_x + num/denom * (y - mean_y) */
        long long num=sw*syx-sy*sx;
        nx=(int)((sx+(num*(98*sw-sy))/denom+sw/2)/sw);
        fx=(int)((sx+(num*(58*sw-sy))/denom+sw/2)/sw);
    }else{
        nx=fx=(int)(sx/sw);
    }
    *near_x=bound(nx,2,WIDTH-3);
    *far_x=bound(fx,2,WIDTH-3);
    if(support_out)*support_out=bound(best_inliers*2,0,61);
    return 1;
}

/* ==================== 通用四方向路口与臂延伸检测 ==================== */

/* 检查垂直线段 x=col, y=[y0..y1] 上是否存在 1 条有效窄引导线（并返回命中行 y） */
static int probe_vert_arm(const Pixel *im,int col,int y0,int y1,int t,int *hit_y){
    if(col<1 || col>=WIDTH-1)return 0;
    y0=bound(y0,1,HEIGHT-2);
    y1=bound(y1,1,HEIGHT-2);
    int runs=0, cur=0, best_y=-1;
    for(int y=y0;y<=y1;y++){
        if(im[y*WIDTH+col]>=t){
            cur++;
        }else if(cur){
            if(cur>=2 && cur<=22){runs++;best_y=y-1-cur/2;}
            cur=0;
        }
    }
    if(cur>=2 && cur<=22){runs++;best_y=y1-cur/2;}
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

/* 臂延伸验证：要求水平出线臂在矩形框外继续延伸 >= 8 px 或直达视野边缘，排除三极管斜腿/开关斜刀/箭头 */
static int verify_arm_extension(const Pixel *im,int edge_x,int arm_y,int dir,const int thresh[3]){
    int steps=0, hits=0, cur_y=arm_y;
    for(int d=3;d<=11;d+=4){
        int x=edge_x+dir*d;
        if(x<=2 || x>=WIDTH-3){
            /* 若框外 2..3 px 即抵近图像边界，至少前一步有支撑即视为延伸至边缘 */
            return hits>=1 || steps==0;
        }
        steps++;
        int found=0, t=vision_row_threshold(thresh,cur_y);
        for(int dy=-3;dy<=3;dy++){
            int yy=bound(cur_y+dy,2,HEIGHT-3);
            if(im[yy*WIDTH+x]>=t){
                /* 水平臂在 x 列处的粗细应沿垂直方向测量，要求为 2..22 px 的独立窄线 */
                int u=yy,dn=yy;
                while(u>0 && im[(u-1)*WIDTH+x]>=t)u--;
                while(dn+1<HEIGHT && im[(dn+1)*WIDTH+x]>=t)dn++;
                int h=dn-u+1;
                if(h>=2 && h<=22){cur_y=(u+dn)/2;found=1;break;}
            }
        }
        if(found)hits++;
    }
    return hits>=2;
}

JunctionView vision_detect_junction(const Pixel *im,const RouteView *v,void (*service)(void)){
    JunctionView jv={0,-1,-1,0,0,0,0};
    int thresh[3];
    vision_band_thresholds(im,thresh);
    if(thresh[1]>=256 && thresh[2]>=256)return jv;

    int near_x=v->near_x, far_x=v->far_x;
    if(!v->valid){
        if(!vision_fit_centerline(im,thresh,&near_x,&far_x,0,service))return jv;
    }

    /* 沿引导线轴线自近向远扫描左/右横向出臂突增 */
    int cand_y=-1, cand_x=near_x, max_l=0, max_r=0;
    for(int y=96;y>=24;y-=2){
        if(service && (y&7)==0)service();
        int cx=bound(far_x+(near_x-far_x)*(y-58)/40,6,WIDTH-7);
        int t=vision_row_threshold(thresh,y);
        int l=0,r=0,w=vision_width_at(im,y,cx,t,&l,&r);
        if(w<12)continue;
        if(l>=18 || r>=18){
            if(cand_y<0){cand_y=y;cand_x=cx;}
            if(l>max_l)max_l=l;
            if(r>max_r)max_r=r;
        }else if(cand_y>=0){
            break;
        }
    }
    if(cand_y<0)return jv;

    /* 存在紧邻二极管三角标志时直接否决，防止误将元件横杠当成岔口 */
    if(v->diode_y>=0 && magnitude_i(v->diode_y-cand_y)<=18)return jv;

    int rx=vision_box_rx(cand_y), ry=vision_box_ry(cand_y);
    int bx0=bound(cand_x-rx,1,WIDTH-2), bx1=bound(cand_x+rx,1,WIDTH-2);
    int by0=bound(cand_y-ry,1,HEIGHT-2), by1=bound(cand_y+ry,1,HEIGHT-2);

    int ports=0;
    if(by1<HEIGHT-2 && probe_horiz_arm(im,by1,bx0,bx1,vision_row_threshold(thresh,by1)))ports|=PORT_DOWN;
    if(by0>1 && probe_horiz_arm(im,by0,bx0,bx1,vision_row_threshold(thresh,by0)))ports|=PORT_UP;

    int ly=cand_y, ry_hit=cand_y;
    if(max_l>=16 && probe_vert_arm(im,bx0,by0,by1,vision_row_threshold(thresh,cand_y),&ly)){
        if(verify_arm_extension(im,bx0,ly,-1,thresh))ports|=PORT_LEFT;
    }
    if(max_r>=16 && probe_vert_arm(im,bx1,by0,by1,vision_row_threshold(thresh,cand_y),&ry_hit)){
        if(verify_arm_extension(im,bx1,ry_hit,1,thresh))ports|=PORT_RIGHT;
    }

    if(!(ports & (PORT_LEFT | PORT_RIGHT)))return jv;
    jv.detected=1;
    jv.cx=cand_x;
    jv.cy=cand_y;
    jv.ports=ports;
    jv.arm_left=max_l;
    jv.arm_right=max_r;
    jv.confidence=((ports&PORT_DOWN)?25:0)+((ports&PORT_UP)?25:0)+
                  ((ports&(PORT_LEFT|PORT_RIGHT))?50:0);
    return jv;
}

/* ==================== 单帧主视觉提取 ==================== */

RouteView route_view_serviced(const Pixel *im,void (*service)(void)){
    RouteView v={0,48,48,-1,-1,-1,0,0};
    int thresh[3];
    vision_band_thresholds(im,thresh);
    int t=vision_adaptive_cut(im);
    v.threshold=t;
    int x=48, nx=0,nn=0,fx=0,fn=0,upper_x=0,upper_n=0;
    int centre[HEIGHT];

    /* 阶段 1：自底向上逐行搜索连续白线中心（使用分带局部阈值与行宽先验，允许空心符号双侧翼合成中心轴） */
    for(int y=119;y>=0;y--){
        if(service && (y&7)==0)service();
        const Pixel *row=im+y*WIDTH;
        int rt=vision_row_threshold(thresh,y);
        if(rt>=256)rt=t;
        int max_w=vision_max_line_width(y);
        if(max_w<17)max_w=17;
        int best=-1,cost=999,first=WIDTH,last=-1,runs=0,first_width=0,last_width=0;
        for(int j=1;j<WIDTH-1;){
            if(!vision_stripe(row,j,rt)){j++;continue;}
            int left=j;while(j<WIDTH && vision_stripe(row,j,rt))j++;
            int width=j-left, c=(left+j-1)/2, delta=magnitude_i(x-c);
            if(width>=2){
                if(!runs){first=left;first_width=width;}
                runs++;last=j-1;last_width=width;
            }
            /* 有效窄引导线：不贴图像左右边界、宽度在当前行先验内、相对上一行跳变在容限内 */
            if(left<=1 || j>=WIDTH-1 || width<2 || width>max_w || delta>(nn?12:32))continue;
            if(delta<cost){cost=delta;best=c;}
        }
        /* 若出现 2~3 条对称白段且跨度在元件最大跨度内、前方存在窄茎，则视为空心元件左右侧翼并取其轴线 */
        int span=last-first+1,axis=(first+last)/2;
        if(runs>=2 && runs<=3 && first>1 && last<WIDTH-2 && span>=20 && span<=vision_max_component_span(y) &&
           magnitude_i(first_width-last_width)<=6 &&
           magnitude_i(axis-x)<=11 && stem_ahead(im,y,axis,rt))best=axis;
        if(best>=0){
            x=best;
            if(y>=88 && y<=109){nx+=x;nn++;}       /* 近端统计带 */
            if(y>=48 && y<=70){fx+=x;fn++;}        /* 远端统计带 */
            if(y>=12 && y<=40){upper_x+=x;upper_n++;} /* 顶区延伸带 */
            if(y>=50 && y<=110)v.support++;
        }
        centre[y]=x;
    }

    /* 阶段 2：近端采样点不足 (nn<7) 时的近距离左臂检查 + 抗元件全局拟合兜底 */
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
        if(!close_arm && vision_fit_centerline(im,thresh,&fit_nx,&fit_fx,&fit_sup,service)){
            v.near_x=fit_nx;v.far_x=fit_fx;v.support=fit_sup;v.valid=COMPONENT_STEM;
            return v;
        }
        /* 宽印刷元件遮挡近端扫描带时，改用中远端窄条纹降速引导（valid=2） */
        if(!close_arm && fn>=15 && v.support>=23 && magnitude_i(fx/fn-48)<=17){
            v.near_x=v.far_x=fx/fn;v.valid=2;
        }
        return v;
    }

    v.near_x=nx/nn;v.far_x=fn>=5?fx/fn:v.near_x;
    v.valid=(v.support>=20);
    if(!v.valid && upper_n>=15 && magnitude_i(upper_x/upper_n-48)<16){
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

    /* 阶段 4：直道期间若被三极管/多断口打散支撑度或带偏斜，尝试 RANSAC 拟合修复 */
    if(v.elbow_y<0 && (v.support<25 || magnitude_i(v.near_x-v.far_x)>14)){
        int fit_nx=v.near_x, fit_fx=v.far_x, fit_sup=0;
        if(vision_fit_centerline(im,thresh,&fit_nx,&fit_fx,&fit_sup,service) &&
           fit_sup>v.support){
            v.near_x=fit_nx;v.far_x=fit_fx;v.support=fit_sup;
            if(!v.valid)v.valid=COMPONENT_STEM;
        }
    }
    return v;
}

RouteView route_view(const Pixel *im){return route_view_serviced(im,0);}
