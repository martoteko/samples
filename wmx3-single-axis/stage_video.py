"""Optional MP4 preview, rendered directly from the same model and CSV files."""
from pathlib import Path
from functools import lru_cache
import subprocess
import sys
import os
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from to_stage_rrd import model, MODES, TITLES, load

FONT = os.environ.get("JP_FONT", "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc")
DATA = [load(Path.cwd(), m) for m in MODES]
PARTS = model()
S = 2
INK, PAPER, SOFT, BLUE, GOLD = "#0b1826", "#f3f7fc", "#a6bfd2", "#4fd6f7", "#ffac51"


@lru_cache(None)
def font(size):
    return ImageFont.truetype(FONT, size*S)


def frame(t):
    image = Image.new("RGB", (1440*S, 900*S), INK)
    d = ImageDraw.Draw(image)

    def txt(x, y, msg, size, color=PAPER, align="lm"):
        d.text((x*S, y*S), msg, fill=color, font=font(size), anchor=align)

    def line(points, color, width=2):
        d.line([(round(x*S),round(y*S)) for x,y in points], fill=color, width=int(width*S))

    def dot(x,y,r,c):
        d.ellipse(((x-r)*S,(y-r)*S,(x+r)*S,(y+r)*S), fill=c)

    txt(50, 38, "WMX3   /   SIMULATION", 18, BLUE)
    txt(48, 96, "XY stage    /    (0, 0) → (1000, 500)", 42)
    txt(1384, 44, "Time", 19, SOFT, "rm")
    txt(1384, 95, f"{t} ms", 41, PAPER, "rm")
    for j,(ms, cycles, xy) in enumerate(DATA):
        left = 40+j*692
        n = t+10
        x,y = xy["feedback"][n]
        d.rounded_rectangle((left*S,150*S,(left+668)*S,812*S),radius=18*S,fill="#14273a")
        txt(left+26,191,TITLES[j],26)
        err = (2*xy["command"][:,1]-xy["command"][:,0])/np.sqrt(5)
        txt(left+642,190,f"Max |d|   {abs(err).max():.2f}",21,GOLD,"rm")
        def proj(u,v,w):
            a, b = u-500, v-250
            return ((left+334+0.358*a+0.106*b)*S,(406+0.072*a-0.234*b-0.280*(w-120))*S)
        def box(center,size,color,dx,dy):
            u,v,z=center
            a,b,h=[v/2 for v in size]
            corners=[proj(u+dx+i*a,v+dy+k*b,z+q*h)
                     for q in (-1,1) for i,k in ((-1,-1),(1,-1),(1,1),(-1,1))]
            for ids,shade in [((0,1,5,4),0.64),((1,2,6,5),0.48),((4,5,6,7),1)]:
                d.polygon([corners[i] for i in ids],fill=tuple(int(c*shade) for c in color))
        for group,dx,dy in zip(PARTS,(0,x,x),(0,0,y)):
            for pos,size,c in sorted(group,key=lambda k:k[0][2]):
                box(pos,size,c,dx,dy)
        d.line([proj(0,0,332),proj(1000,500,332)], fill="#f0f4f9", width=3*S)
        path=[proj(u,v,332) for u,v in xy["command"][:n+1]]
        d.line(path, fill="#f78a1e", width=4*S)
        px,py=proj(x,y,332)
        dot(px/S,py/S,8,INK)
        dot(px/S,py/S,5,BLUE)
        txt(left+26,602,"d",19,SOFT)
        txt(left+642,602,f"X  {int(x)}     Y  {int(y)}",20,BLUE,"rm")
        def chart(i,err):
            return (left+62+i*1.41,704-err*2.45)
        for val in (-20,0,20):
            line([chart(0,val),chart(410,val)],"#506783" if val==0 else "#29405a",1)
            txt(left+50,chart(0,val)[1],str(val),15,SOFT,"rm")
        for stamp in (0,100,200,300,400):
            line([chart(stamp,25), chart(stamp,-25)],"#29405a",1)
            txt(chart(stamp,0)[0],784,str(stamp)+(" ms" if stamp==400 else ""),15,SOFT,"mm")
        line([chart(i,err[i+10]) for i in range(411)],"#54657a",2)
        line([chart(i,err[i+10]) for i in range(t+1)],GOLD,3)
        line([chart(t,25),chart(t,-25)],PAPER,1)
        dot(*chart(t,err[n]),5,GOLD)
    for x,c,label in [(58,PAPER,"Reference"),(245,GOLD,"Command"),(416,BLUE,"Feedback")]:
        dot(x,855,6,c)
        txt(x+18,855,label,19)
    txt(1385,855,"d = (2Y − X) / √5",18,SOFT,"rm")
    return image.resize((1440,900), Image.Resampling.LANCZOS)


if __name__ == "__main__":
    if "--still" in sys.argv:
        frame(120).save("xy-stage.webp", quality=90)
    else:
        times = [0]*20 + list(range(0,411,2)) + [410]*44
        with subprocess.Popen(["ffmpeg","-n","-loglevel","error","-f","rawvideo","-pix_fmt","rgb24",
            "-s","1440x900","-r","30","-i","-","-vcodec","libx264","-crf","16","-threads","4",
            "-pix_fmt","yuv420p","-movflags","+faststart","xy-stage.mp4"], stdin=subprocess.PIPE) as p:
            for time in times:
                p.stdin.write(frame(time).tobytes())
        sys.exit(p.returncode)
