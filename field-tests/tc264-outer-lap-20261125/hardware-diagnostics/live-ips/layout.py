"""Render the fixed Chinese labels and digit glyphs for the 240 x 135 panel."""
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
cn = "C:/Windows/Fonts/msyh.ttc"
mono = "C:/Windows/Fonts/consolab.ttf"
DIGITS = "0123456789-.+?"


def text(canvas, xy, value, size=14, font=cn):
    canvas.text(xy, value, font=ImageFont.truetype(font, size), fill=1, anchor="lt")


def layout(page):
    img = Image.new("1", (240, 135)); draw = ImageDraw.Draw(img)
    text(draw, (3, 2), ("行走  1/2", "惯性  2/2")[page], 17)
    text(draw, (133, 4), "电池"); text(draw, (225, 4), "V")
    draw.line((1, 20, 238, 20), fill=1)
    if page == 0:
        for x, label in ((110, "左轮"), (187, "右轮")):
            text(draw, (x, 24), label)
        for y, label in ((44, "轮速 RPM"), (62, "编码计数"), (81, "电机轴 RPM")):
            text(draw, (3, y), label)
        for x in (127, 203): text(draw,(x,81),"--",15,mono)
        draw.line((1,99,238,99),fill=1)
        text(draw,(3,103),"车速 -- m/s",13); text(draw,(100,103),"均轮",13); text(draw,(209,103),"r/s",13,mono)
        text(draw,(3,121),"风扇 RPM --",13);text(draw,(103,121),"无测速线",13)
    else:
        text(draw,(4,24),"轴");text(draw,(60,24),"加速度 g");text(draw,(150,24),"角速度 °/s")
        for y,label in ((44,"X"),(63,"Y"),(82,"Z")): text(draw,(8,y),label,16,mono)
        draw.line((1,100,238,100),fill=1)
        text(draw,(3,105),"编码脚电平",13);text(draw,(105,105),"左",13);text(draw,(174,105),"右",13)
        text(draw,(3,121),"IMU  0x6B",13);text(draw,(117,121),"传感器坐标系",13)
    return img


def write_array(file, name, rows):
    file.write(f"static const unsigned char {name}[][{len(rows[0])}]={{\n")
    for data in rows:
        file.write("{\n")
        for i in range(0,len(data),32):file.write(",".join(str(x) for x in data[i:i+32])+",\n")
        file.write("},\n")
    file.write("};\n")


if __name__=="__main__":
    backgrounds=[layout(i).tobytes() for i in (0,1)]
    glyphs=[]
    font=ImageFont.truetype(mono,15)
    for c in DIGITS:
        img=Image.new("1",(9,16));d=ImageDraw.Draw(img)
        d.text((0,12),c,fill=1,font=font,anchor="ls")
        glyphs.append(img.tobytes())  # 16 rows, 2 bytes per row
    with (HERE/"layout.inc").open("w",encoding="ascii") as f:
        write_array(f,"page_bits",backgrounds)
        write_array(f,"glyph",glyphs)
