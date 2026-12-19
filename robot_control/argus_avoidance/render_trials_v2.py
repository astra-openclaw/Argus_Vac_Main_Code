import json, math, subprocess
from PIL import Image,ImageDraw,ImageFont
from functools import lru_cache
trials=[json.load(open(r+'-1.json')) for r in ['lounge','doorway','dining']]
W,H=1440,696
@lru_cache(None)
def font(size,b=True):
 return ImageFont.truetype('/usr/share/fonts/truetype/lato/Lato-'+('Bold' if b else 'Regular')+'.ttf',size)
def label(x,y,t,n=20,c='#f5faff',b=True,anchor='la'):
 d.text((x,y),t,font=font(n,b),fill=c,anchor=anchor)
base=Image.new('RGB',(W,H),'#091624')
d=ImageDraw.Draw(base)
label(36,20,'ARGUS   /   V2',21,'#66dfd4')
label(222,16,'Closed-loop simulation',29)
label(36,640,'●   LiDAR returns',20,'#ffbb55')
d.line((244,654,269,654),"#61ede0",4);label(280,640,"Axle path",20,"#61ede0")
d.polygon([(452,644),(470,654),(452,664)],fill="white");label(482,640,"Heading",20)
label(1399,640,'1 square = 0.5 m     /     10× speed',20,'#adc6d9',False,'ra')
maps=[]
for i,T in enumerate(trials):
 R=T['room']; x=28+i*468
 label(x+2,77,['01    Lounge','02    Doorway','03    Dining room'][i],25)
 w,h=R['width'],R['height']
 def xy(a,b,x=x,w=w,h=h):return (round(x+220+(a-w/2)*97),round(323+(h/2-b)*97))
 maps.append(xy)
 d.rectangle([xy(0,h),xy(w,0)],fill='#11293c')
 for k in range(1,math.ceil(w*2)):d.line([xy(k/2,0),xy(k/2,h)],'#1c3a50')
 for k in range(1,math.ceil(h*2)):d.line([xy(0,k/2),xy(w,k/2)],'#1c3a50')
 for a,b,c,e in R['boxes']:d.rounded_rectangle([xy(a,e),xy(c,b)],4,fill='#425d74',outline='#95afbe',width=2)
 for a,b,r in R['posts']:
  r=max(.035,r)
  d.ellipse([xy(a-r,b+r),xy(a+r,b-r)],fill='#7d96ae',outline='#ecf2f8')
 d.rectangle([xy(0,h),xy(w,0)],outline='#90a8b9',width=3)
def frame(k):
 global d
 img=base.copy();d=ImageDraw.Draw(img)
 label(1400,16,'%02d:%02d'%(k//300,(k//5)%60),30,'#e1ecf8',True,'ra')
 for i,T in enumerate(trials):
  xy=maps[i];trace=T['trace'];p=trace[min(k,len(trace)-1)]; x,y,a=p['pose']
  def tr(u,v):return xy(x+u*math.cos(a)-v*math.sin(a),y+u*math.sin(a)+v*math.cos(a))
  pts=[xy(*q['pose'][:2]) for q in trace[:k+1]]
  if len(pts)>1:d.line(pts,fill='#5ce4da',width=4)
  if p['ranges']:
   for j,z in enumerate(p['ranges']):
    if z is None or not math.isfinite(z):continue
    th=math.radians(7.5-5*(j+.5));u,v=tr(.08+z*math.cos(th),z*math.sin(th))
    d.ellipse((u-2,v-2,u+2,v+2),'#ffbb55')
  d.polygon([tr(-.18,.19),tr(.22,.19),tr(.22,-.19),tr(-.18,-.19)],fill='#09877f',outline='#aef7ec',width=2)
  d.polygon([tr(.17,0),tr(-.09,.11),tr(-.04,0),tr(-.09,-.11)],fill='white')
  left=35+i*468;status=p['state'].replace('_',' ')
  label(left,552,status,21,'#6de5da' if status in ('EXPLORE','REORIENT') else '#ffca82')
  label(left+422,552,'Gap %.0f cm'%(100*p['clearance']),20,'#d0dfea',False,'ra')
  d.line((left,596,left+422,596),'#294858',5)
  d.line((left,596,left+422*p['t']/300,596),'#5ce4da',5)
 return img
end=max(len(T['trace']) for T in trials)-1
frame(end).resize((900,435)).save('preview.png')
proc=subprocess.Popen(['ffmpeg','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24','-s',f'{W}x{H}','-r','10','-i','-','-c:v','libx264','-threads','4','-crf','17','-pix_fmt','yuv420p','-movflags','+faststart','argus.mp4'],stdin=subprocess.PIPE)
for k in [*range(0,end,5), *([end]*18)]:proc.stdin.write(frame(k).tobytes())
proc.stdin.close()
assert proc.wait()==0
