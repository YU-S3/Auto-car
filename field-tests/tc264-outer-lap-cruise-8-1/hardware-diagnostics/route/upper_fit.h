/* Fit the exposed guide above a printed component. All coordinates are on
   the 96-column field; no row or individual pixel has to contain the line. */
enum { FIT_ROWS=17, FIT_FIRST_Y=6, FIT_STEP=4 };
typedef struct { int x16,slope16; unsigned mask; } UpperFit;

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
    /* Consensus across separated observations. Reject isolated outliers and
       missing rows, then refit the inliers. x16 is at sample index 10 (y=46). */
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
    /* A transverse arm leading out of frame can be a route decision. Do
       not use it as evidence of a printed component on the current leg. */
    int cut=adaptive_cut(im),crossings=0;
    for(int y=30;y<HEIGHT;y+=3){
        if(service && !(y%12))service();
        int axis=(fit->x16+slope*(y-(FIT_FIRST_Y+10*FIT_STEP))/FIT_STEP+8)/16;
        int left,right;
        if(!width_at(im,y,axis,cut,&left,&right))continue;
        if((left>=24 && axis-left<=1) || (right>=24 && axis+right>=WIDTH-2)){
            if(++crossings>=2)return 0;
        }
    }
    return 1;
}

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
