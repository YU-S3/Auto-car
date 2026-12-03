"""Draw metric straight paint and place unwarped symbol cutouts from the clean survey artwork."""
import math

from PIL import Image, ImageDraw


def render(artwork, x, y, xp, yp, origin, span, size=(1440,582), line_width=2.0):
    src=Image.open(artwork).convert('RGB')
    zoom=4
    px=zoom*span[0]/(x['R']-x['L'])
    py=zoom*span[1]/(y['Z']-y['T'])
    floor=Image.new('RGB',(size[0]*zoom,size[1]*zoom),src.getpixel((0,0)))
    pen=ImageDraw.Draw(floor)
    def pixel(a,b):
        return (round(zoom*origin[0]+px*a),round(zoom*origin[1]+py*b))
    def road(*points):
        for (a,b),(c,d) in zip(points,points[1:]):
            length=math.hypot(c-a,d-b)
            nx=(b-d)*line_width/(2*length)
            ny=(c-a)*line_width/(2*length)
            pen.polygon([pixel(a+nx,b+ny),pixel(c+nx,d+ny),
                         pixel(c-nx,d-ny),pixel(a-nx,b-ny)],fill='white')
        for a,b in points:
            r=line_width/2
            pen.ellipse([pixel(a-r,b-r),pixel(a+r,b+r)],fill='white')

    L,B,C,D,E,F,G,H,I,J,R=(x[k] for k in 'LBCDEFGHIJR')
    top,bottom,arm,bar,box,inner,lower,rail=(y[k] for k in ['T','Z','arm','lbar','box','inner','low','rail'])
    road((L,top),(R,top),(R,bottom),(L,bottom),(L,top))
    # Two sloping leads meet different y coordinates on the outer transistor and the central diode.
    shoulder=x['shoulder']
    road((L,bar),(shoulder*.55,bar),(shoulder,arm),(E-(x['transistor']-E)*1.35,arm),(E,y['midtri1']))
    road((B,arm),(B,lower),(D,lower),(D,inner))
    road((C,bottom),(C,inner),(E,inner))
    road((E,top),(E,bottom))
    road((x['transistor'],rail),(R,rail))
    road((F,rail),(F,bottom))
    road((G,rail),(G,box),(J,box),(J,rail))
    road((I,top),(I,box))
    road((H,rail),(H,bottom))

    def stamp(bounds, src_anchor, dest_anchor, cm_per_u, cm_per_v):
        # Each entire glyph uses one affine scaling in physical coordinates.
        # Only the short leads within its crop are overlaid on the road.
        u,v=src_anchor
        a,b=dest_anchor
        l,t,r,h=bounds
        ul=pixel(a+(l-u)*cm_per_u,b+(t-v)*cm_per_v)
        br=pixel(a+(r-u)*cm_per_u,b+(h-v)*cm_per_v)
        part=src.crop(bounds).resize((br[0]-ul[0],br[1]-ul[1]),Image.Resampling.LANCZOS)
        floor.paste(part,ul)
    def xscale(a,b):
        return (x[b]-x[a])/(xp[b]-xp[a])
    def yscale(a,b):
        return (y[b]-y[a])/(yp[b]-yp[a])
    def horizontal(a,b,row,bounds):
        k=xscale(a,b)
        stamp(bounds,(xp[a],yp[row]),(x[a],y[row]),k,k)
    def vertical(col,a,b,bounds):
        k=yscale(a,b)
        stamp(bounds,(xp[col],yp[a]),(x[col],y[a]),k,k)
    # Outside loop, clockwise from the top diode.
    horizontal('led0','led1','T',(2341,45,2439,242))
    stamp((2797,59,2995,201),(xp['I'],yp['T']),(I,top),xscale('fork0','fork1'),yscale('T','forkbase'))
    horizontal('coil0','coil1','T',(3168,57,3353,166))
    vertical('R','bat0','bat1',(3530,248,3742,393))
    vertical('R','sw0','sw1',(3560,705,3669,851))
    for col,a,b in [('L','llamp0','llamp1'),('R','rlamp0','rlamp1')]:
        u=round(xp[col])
        vertical(col,a,b,(u-77,1096,u+77,1251))
    horizontal('circ0','circ1','Z',(2807,1326,2992,1514))

    # The bottom diode has a third lead descending from J. Place it with its
    # parent glyph to preserve the diagonal's direction all the way to the pin.
    k=xscale('bd0','bd1')
    road((J,rail),(J,bottom+(1325-yp['Z'])*k))
    horizontal('bd0','bd1','Z',(3184,1324,3326,1492))
    # The forked bottom contacts are 7 cm across, the full symbols 14.5 cm high.
    for col,a,b,cap in [('E','p10','p11','cap0'),('F','p20','p21','cap20')]:
        u=round(xp[col])
        stamp((u-101,1256,u+101,1430),(xp[col],yp['Z']),(x[col],bottom),xscale(a,b),yscale(cap,'Z'))
    # Internal coils, resistor, diode and current-source markings.
    horizontal('lc0','lc1','arm',(655,409,857,516))
    horizontal('wave0','wave1','arm',(1129,417,1350,538))
    horizontal('source0','source1','inner',(1391,633,1611,788))
    horizontal('res0','res1','rail',(2838,904,2994,1003))
    vertical('B','btri0','btri1',(358,801,573,930))
    vertical('C','ctri0','ctri1',(755,876,909,1024))
    vertical('D','dtri0','dtri1',(1142,900,1283,1026))
    vertical('H','htri0','htri1',(2566,1090,2709,1217))
    # Crop only the bodies at the two sloping branches. The long slanted wires
    # are drawn above using the endpoint coordinates from the new registration.
    vertical('L','lbar','ltri1',(133,492,279,594))
    vertical('E','midtri0','midtri1',(1623,319,1777,439))
    stamp((1690,845,1808,1032),(xp['E'],yp['rail']),(E,rail),
          xscale('E','transistor'),yscale('trans0','trans1'))
    # The clear gap in each capacitor is retained from the supplied bitmap.
    vertical('G','gcap0','gcap1',(2395,683,2543,786))
    vertical('J','jcap0','jcap1',(3123,682,3266,754))
    stamp((2793,385,2959,546),(xp['I'],yp['box']),(I,box),
          xscale('itop0','itop1'),yscale('icap0','box'))
    return floor.resize(size,Image.Resampling.LANCZOS)
