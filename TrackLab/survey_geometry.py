"""Shared landmark registration of the clean artwork and the numbered course."""
import re
import xml.etree.ElementTree as ET
from zipfile import ZipFile

import numpy as np

NS = {"p":"http://schemas.openxmlformats.org/presentationml/2006/main",
      "a":"http://schemas.openxmlformats.org/drawingml/2006/main"}
# Native pixels in track-design.png. Rows and columns localize deformations so that
# symbols with similar coordinates on different roads can have different dimensions.
XP = dict(L=205.5,B=501.5,C=831.5,D=1211.5,E=1699.5,F=2135.5,G=2467.5,
          H=2637.5,I=2875.5,J=3193.5,R=3635.5,shoulder=315,lc0=659,lc1=853,
          wave0=1134,wave1=1344,source0=1415,source1=1563,transistor=1794,
          led0=2346,led1=2424,fork0=2801,fork1=2952,coil0=3173,coil1=3349,
          res0=2842,res1=2989,p10=1654,p11=1746,p20=2090,p21=2182,
          circ0=2810,circ1=2990,bd0=3248,bd1=3321)
YP = dict(T=111.5,Z=1419.5,arm=463.5,lbar=499.5,ltri1=590,llamp0=1100,llamp1=1247,
          btri0=806,btri1=926,low=1201.5,inner=709.5,ctri0=880,ctri1=1019,
          dtri0=903,dtri1=1019,midtri0=324,midtri1=435,trans0=851,trans1=1025,
          rail=953.5,cap0=1262,cap20=1262,box=535.5,gcap0=690,gcap1=780,
          htri0=1094,htri1=1211,forkbase=188,icap0=392,jcap0=686,jcap1=747,
          bat0=251,bat1=389,sw0=710,sw1=848,rlamp0=1100,rlamp1=1247)


def labels(survey):
    with ZipFile(survey) as deck:
        root = ET.fromstring(deck.read("ppt/slides/slide1.xml"))
    result = {}
    for shape in root.findall("p:cSld/p:spTree/p:sp",NS):
        text = "".join(t.text or "" for t in shape.findall(".//a:t",NS)).strip()
        match = re.fullmatch(r"(\d+(?:\.\d+)?)\s*cm",text)
        if match:
            result[int(shape.find("p:nvSpPr/p:cNvPr",NS).get("id"))] = float(match[1])
    return result


def numbered_route(mx, my):
    # Start dot is a location on the dimension drawing, proportional between
    # the left edge and the central T; the independent test start is 170 cm.
    start=mx["E"]*(841.5-132.5)/(1018-132.5)
    corners=[("L","T"),("L","Z"),("C","Z"),("C","inner"),("E","inner"),("E","arm"),
             ("B","arm"),("B","low"),("D","low"),("D","inner"),("E","inner"),("E","Z"),
             ("F","Z"),("F","rail"),("G","rail"),("G","box"),("J","box"),("J","rail"),
             ("H","rail"),("H","Z"),("R","Z"),("R","T")]
    vertices=np.array([[start,0],*[(mx[x],my[y]) for x,y in corners],[start,0]])/100
    # Arrow centres digitized from route-reference.jpg (1983 x 793).
    # Interpolate only between the surrounding homologous features on that road.
    # The numbers identify visits; they are not painted in the camera texture.
    reference=[
        (0,419,108,"L",736,"start"),(1,500,310,"ltri1",570,"llamp0"),
        (3,679,621,"low",733,"Z"),(3,493,457,"ctri0",526,"ctri1"),
        (4,699,623,"D",735,"source0"),(5,295,222,"midtri1",370,"inner"),
        (6,544,438,"lc1",590,"wave0"),(7,435,417,"btri0",475,"btri1"),
        (9,496,470,"dtri0",525,"dtri1"),(10,819,807,"source1",879,"E"),
        (11,433,370,"inner",455,"trans0"),(11,615,519,"trans1",649,"cap0"),
        (12,991,900,"p11",1080,"p20"),(13,609,486,"rail",649,"cap20"),
        (14,1190,1102,"F",1277,"G"),(15,377,355,"gcap0",402,"gcap1"),
        (17,387,355,"jcap0",402,"jcap1"),(18,1500,1467,"res0",1541,"res1"),
        (19,611,569,"htri0",634,"htri1"),(20,1515,1450,"circ0",1540,"circ1"),
        (21,608,569,"rlamp0",643,"rlamp1"),(21,271,195,"bat1",375,"sw0"),
        (22,1181,879,"E",1187,"led0"),(22,805,736,"start",879,"E")]
    markers=[]
    for leg,q,q0,k0,q1,k1 in reference:
        a,b=vertices[leg:leg+2]
        axis=int(abs(b[1]-a[1])>abs(b[0]-a[0]))
        coords=my if axis else dict(mx,start=start)
        v=(coords[k0]+(q-q0)/(q1-q0)*(coords[k1]-coords[k0]))/100
        fraction=(v-a[axis])/(b[axis]-a[axis])
        assert 0<fraction<1 and q0<=q<=q1
        pt=a+fraction*(b-a)
        head=("N" if b[1]<a[1] else "S") if axis else ("W" if b[0]<a[0] else "E")
        markers.append(dict(x=round(pt[0],6),y=round(pt[1],6),segment=leg,
                            fraction=round(fraction,6),heading=head))
    return start, vertices, markers
