enum { TOP=16, BOTTOM=96, STEP=4, ROWS=(BOTTOM-TOP)/STEP+1 };
enum { UPPER_ROWS=13 };
enum { UPPER_SHIFTS=2, UPPER_SAMPLES=UPPER_ROWS+UPPER_SHIFTS };
typedef struct { int n, x[ROWS]; } Stem;

/* Return two-sided bright stripes with enough dark surround to resolve them.
   A broad patch that reaches the frame edge cannot seed a track. */
static int stripes(const Pixel *row,int threshold,unsigned char *centres){
    int count=0;
    for(int x=0;x<WIDTH;){
        if(row[x]<threshold){x++;continue;}
        int a=x++;
        while(x<WIDTH && row[x]>=threshold)x++;
        int w=x-a;
        if(w<2 || w>13 || a<2 || x>WIDTH-2)continue;
        int bright=row[(a+x-1)/2],left=row[a-2],right=row[x+1];
        if(bright-left>=24 && bright-right>=24)centres[count++]=(a+x-1)/2;
    }
    return count;
}

static int through_stem(const Pixel *im,RouteView v,Stem *result,void (*service)(void)){
    if(v.threshold>255 || v.elbow_y>=0 || (v.valid && v.side_y>=0))return 0;
    unsigned char centres[ROWS][WIDTH/3+1];int counts[ROWS];
    for(int j=0;j<ROWS;j++){
        if(service && !(j%4))service();
        counts[j]=stripes(im+(TOP+j*STEP)*WIDTH,v.threshold,centres[j]);
    }
    /* Only request a fallback where the near field actually has competing
       narrow features. The ordinary detector handles isolated clean tracks. */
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
        /* A side hint on a failed near-line trace may belong to another bar.
           Check long transverse arms at the winning line itself as well. */
        int transverse=0;
        for(int y=TOP;y<=116;y+=2){
            int l,r,cx=path.x[0]+dx*(y-TOP)/(BOTTOM-TOP);
            width_at(im,y,cx,v.threshold,&l,&r);
            transverse=(l>=32 || r>=32)?transverse+1:0;
            if(transverse>=2){aligned=0;break;}
        }
        if(!aligned)continue;
        /* Where thin edges merge at the printed bars, the extrapolated axis
           must still intersect a bounded bright feature on several near rows. */
        int contacts=0;
        for(int y=98;y<=114;y+=2){
            int l,r,cx=path.x[0]+dx*(y-TOP)/(BOTTOM-TOP);
            int w=width_at(im,y,cx,v.threshold,&l,&r);
            if(w>=2 && w<=40 && cx-l>0 && cx+r<WIDTH-1)contacts++;
        }
        if(contacts<4)continue;
        if(++candidates>1)return 0;
        *result=path;
    }
    return candidates;
}

/* A printed body may occupy the entire near measurement band. Measure the
   exposed stem above it, on both VSYNC fields, without inventing a near edge. */
static void upper_columns(const Pixel *im,int cut,int xs[UPPER_SAMPLES],void (*service)(void)){
    unsigned char centres[WIDTH/3+1];
    for(int i=0;i<UPPER_SAMPLES;i++){
        if(service && !(i&3))service();
        int n=stripes(im+(12+4*i)*WIDTH,cut,centres);
        xs[i]=n==1?centres[0]:(n?-2:-1);
    }
}
static int upper_stem(const Pixel *im,int cut,const int xs[UPPER_SAMPLES],int start){
    int count=0,first=-1,last=-1;
    for(int i=0;i<start+UPPER_ROWS;i++){
        /* A lower window may skip empty sky or a broad bar, never two branches. */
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
        if(width_at(im,y,0,cut,&edge_l,&edge_r)>=22 ||
           width_at(im,y,WIDTH-1,cut,&edge_l,&edge_r)>=22)return 0;
        int l,r;
        int axis=xs[last]+(xs[last]-xs[first])*(y-(12+4*last))/(4*(last-first));
        int w=width_at(im,y,axis,cut,&l,&r);
        if(w>=14 && w<=56 && axis-l>1 && axis+r<WIDTH-2){
            contacts++;
            if(y<=84)upper_contact=1;
        }
    }
    return contacts>=4 && upper_contact;
}

