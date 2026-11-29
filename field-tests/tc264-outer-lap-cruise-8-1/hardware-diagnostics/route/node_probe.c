/* Host-only replay. Feed consecutive 96x120 fields; no target or motor I/O. */
#include <stdio.h>
#include <string.h>
#include "vision.h"
#include "field.h"
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

enum { DOWN=1, LEFT=2, UP=4, RIGHT=8 };

/* Require one complete dark/light/dark stripe on a box edge. Multiple
   crossings make that edge ambiguous (not equivalent to a closed edge). */
static int crossing(const Pixel *p, int step, int length){
    if(p[0] || p[(length-1)*step])return -1;
    int pairs=0, run=0;
    for(int i=1;i<length;i++){
        if(p[i*step])run++;
        else if(run){
            if(run<2 || run>17)return -1;
            pairs++;run=0;
        }
    }
    return pairs>1?-1:pairs;
}

static int ports_at(const Pixel *mask,int x,int y){
    int dx=19,dy=13;
    if(x-dx<0 || x+dx>=WIDTH || y-dy<0 || y+dy>=HEIGHT)return 0;
    const Pixel *top=mask+(y-dy)*WIDTH+x-dx;
    const Pixel *bottom=top+2*dy*WIDTH;
    int d=crossing(bottom,1,2*dx+1),l=crossing(top,WIDTH,2*dy+1);
    int u=crossing(top,1,2*dx+1),r=crossing(top+2*dx,WIDTH,2*dy+1);
    if(d!=1 || l<0 || u<0 || r<0)return 0;
    return DOWN | l*LEFT | u*UP | r*RIGHT;
}

static int node(const Pixel *mask,int *box_x,int *box_y){
    int x=WIDTH/2,left[4]={0},right[4]={0},stem=0,wide=0;
    for(int y=HEIGHT-1;y>=16;y--){
        int best=-1,min_dist=100,start=0,end=0;
        for(int i=0;i<WIDTH;){
            if(!mask[y*WIDTH+i]){i++;continue;}
            int l=i;
            while(i<WIDTH && mask[y*WIDTH+i])i++;
            int r=i-1;
            if(r-l+1<2)continue;
            int dist=x<l?l-x:x>r?x-r:0;
            if(dist<min_dist){min_dist=dist;best=(l+r)/2;start=l;end=r;}
        }
        if(best<0 || min_dist>(stem?6:28)){stem=0;wide=0;continue;}
        if(stem>=4){
            int k=stem%4,anchor=(left[k]+right[k])/2;
            if(left[k]-start>=12 || end-right[k]>=12){
                int ports=ports_at(mask,anchor,y);
                if(ports&(LEFT|RIGHT)){*box_x=anchor;*box_y=y;return ports;}
            }
        }
        if(end-start+1>17){
            if(++wide>5){stem=0;wide=0;}
            continue;
        }
        x=best;left[stem%4]=start;right[stem%4]=end;stem++;wide=0;
    }
    return 0;
}

int main(int argc,char **argv){
#ifdef _WIN32
    _setmode(_fileno(stdin),_O_BINARY);
    _setmode(_fileno(stdout),_O_BINARY);
#endif
    Pixel im[WIDTH*HEIGHT],mask[WIDTH*HEIGHT];
    if(argc==2 && !strcmp(argv[1],"decode")){
        Pixel raw[30000];size_t n=fread(raw,1,sizeof raw,stdin);
        if(!unpack_pixels(raw,raw+n,im))return 0;
        return fwrite(im,1,sizeof im,stdout)!=sizeof im;
    }
    if(argc!=1)return 2;
    while(fread(im,1,sizeof im,stdin)==sizeof im){
        RouteView v=route_view(im);
        for(unsigned i=0;i<sizeof im;i++)mask[i]=im[i]>=v.threshold;
        int x=-1,y=-1,ports=node(mask,&x,&y);
        printf("%d %d %d %d %d %d %d %d %d %d %d\n",v.valid,v.near_x,v.far_x,
               v.elbow_y,v.side_y,v.diode_y,v.support,v.threshold,ports,x,y);
    }
    return ferror(stdin)||ferror(stdout);
}
