import cv2 as c,numpy as np,json,subprocess,sys
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont
from scipy.interpolate import PchipInterpolator
d=Path('observations/fridge1215/showcase')
s=json.load(open('.openrua/semantic_map/demo-merged/observations.json'))
plant,fridge=[next(o for o in s['objects'] if o['label']==k) for k in ['potted plant','refrigerator']]
log=json.load(open(d/'all.json'));q=np.load(d/'all.npy')
t=PchipInterpolator([0,15,133,206,414,465,548,577,831,855,899],[0,0,112,351,850,950,1168,1178,1702,1712,1712])
v=c.VideoCapture(str(d/'kitchen.mp4'))
bg=Image.new('RGB',(1600,900),'#0b131e');g=ImageDraw.Draw(bg)
white='#f7fafc';dim='#a0b6ca';mint='#50e6c3';gold='#ffbe55'
def txt(x,y,a,size=22,col=white):
 g.text((x,y),a,font=ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',size,index=2),fill=col,anchor='lm')
def box(x,y,w,h):g.rounded_rectangle((x,y,x+w,y+h),16,fill='#152332')
txt(32,47,'OpenRUA',32,mint);txt(208,47,'厨房任务   /   找到冰箱并打开右门',28);txt(1280,47,'语义地图  ·  离线回放',24,dim)
box(32,718,1064,154);box(1120,94,448,480);box(1120,594,448,278)
txt(1142,126,'语义地图',24);txt(1430,126,'俯视图',19,dim)
m=c.imread('.openrua/navmap/verified-kitchen-20261214/map.pgm',0)
r=np.full((*m.shape,3),(24,39,54),np.uint8);r[m>230]=(58,78,96);r[m<50]=(148,164,177)
bg.paste(Image.fromarray(c.resize(r,(370,377),interpolation=c.INTER_NEAREST)),(1158,152))
def pt(x,y,*_):return round(1158+(x+.30)*74),round(529-(y+4.8)*74)
path=np.array([pt(*a[1:]) for a in log])
for loc,name,col,dx,dy in [(fridge['world_xyz'],'冰箱',gold,11,-25),(plant['world_xyz'],'盆栽','#aff4af',-18,25),(log[351][1:],'停靠点',white,-34,30)]:
 x,y=pt(*loc);g.ellipse((x-8,y-8,x+8,y+8),fill=col);txt(x+dx,y+dy,name,18,col)
txt(1142,546,'绿色轨迹为底盘实际行驶路径',17,dim)
txt(1142,625,'建图时的识别结果',21)
im=Image.open('.openrua/ovimap/20261213T073540Z-scan/color/14.jpg').resize((244,183))
bg.paste(im,(1142,661))
obs=next(o for o in s['observations'] if o['frame']==14 and o['label']==fridge['label'])
g.rectangle(tuple(round(a*244/640)+[1142,661][i%2] for i,a in enumerate(obs['box_xyxy'])),outline=gold,width=3)
txt(1407,685,'冰箱',24,gold);txt(1407,731,'检测分数',17,dim);txt(1407,761,'%.3f'%obs['score'],22);txt(1407,816,'2 次观测',18,dim)
txt(56,757,'任务阶段',19,dim);txt(427,757,'冰箱表面坐标  /  米',19,dim);txt(427,816,'%.2f,  %.2f,  %.2f'%tuple(fridge['world_xyz']),26,gold);txt(861,757,'右门开度',19,dim)
cache={}
def panel(phase):
 global g
 if phase not in cache:
  p=bg.copy();g=ImageDraw.Draw(p);txt(56,816,phase,28,mint)
  cache[phase]=c.cvtColor(np.asarray(p),c.COLOR_RGB2BGR)
 return cache[phase].copy()
preview=len(sys.argv)==1
if not preview:enc=subprocess.Popen(['ffmpeg','-loglevel','error','-y','-f','rawvideo','-pix_fmt','bgr24','-s','1600x900','-r','30','-i','-','-c:v','libx264','-preset','veryfast','-crf','17','-pix_fmt','yuv420p','-movflags','+faststart',sys.argv[1]],stdin=subprocess.PIPE)
for j in ([782] if preview else range(900)):
 if preview:v.set(1,j)
 ok,frame=v.read();assert ok
 i=int(round(float(t(j))));key,x,y,h=log[i]
 phase='导航至冰箱' if key=='navigate' else '闭合夹爪' if key=='close' else '向外拉门' if key.startswith('pull') else '松开夹爪' if key=='open' else '对准把手'
 a=panel(phase);a[94:693,32:1096]=c.resize(frame,(1064,599),interpolation=c.INTER_AREA)
 c.polylines(a,[path[:i+1]],False,(195,230,80),5,c.LINE_AA)
 u,w=pt(x,y);c.circle(a,(u,w),10,(195,230,80),-1,c.LINE_AA)
 c.arrowedLine(a,(u,w),(u+round(24*np.cos(h)),w-round(24*np.sin(h))),(255,255,255),3,c.LINE_AA,tipLength=.4)
 deg=abs(np.degrees(q[i,50]-q[0,50]));st='%.1f'%deg
 c.putText(a,st,(860,830),0,1.3,(255,255,255),2,c.LINE_AA);c.circle(a,(866+c.getTextSize(st,0,1.3,2)[0][0],804),5,(255,255,255),2,c.LINE_AA)
 if preview:c.imwrite('/tmp/kitchen_sem.png',a)
 else:enc.stdin.write(a.tobytes())
if not preview:enc.stdin.close();assert enc.wait()==0
