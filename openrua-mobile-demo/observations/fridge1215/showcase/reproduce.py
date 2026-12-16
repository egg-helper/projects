import sys
from pathlib import Path
root = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(root / '.cache/openrua/mobile-python'))
import numpy as np,yaml,json,sys,math,time
from openrua.robot.sim.bridge.environments.robocasa365 import RoboCasaLoader
from openrua.robot.sim.bridge.engines.robosuite import Robosuite
from openrua.robot.sim.bridge.ros.joints import build_joint_map
d=root/'openrua-mobile-demo/observations/fridge1215'
out=d/'showcase';out.mkdir(exist_ok=True)
cfg=yaml.safe_load((root/'.cache/openrua/runs/mobile/config.yaml').read_text())
loader=RoboCasaLoader()
env,ctx=loader.create(cfg,'CloseBlenderLid',0)
loader.reset(env,ctx,{'seed':0})
for name in env.observation_names:
 if 'image' in name or 'depth' in name:env.modify_observable(name,'enabled',False)
e=Robosuite(env,cfg)
a=cfg['machine']['arms'][0]
jm={k:q for k,q,v in build_joint_map(e,cfg)}
idx=np.array([jm[k] for k in a['joints']])
e.bind_arms([(idx,a['hand_body'])])
def pose():
 p,_,R=e.body_pose('mobilebase0_base')
 return np.r_[p[:2],np.arctan2(R[1,0],R[0,0])]
print('START',pose(),e.qpos()[idx],[(n,q) for n,q,_ in e.joints() if 'fridge' in n.lower()],flush=True)
print('cams',env.sim.model.camera_names)
def tick(cmd=None,q=None,g=-1):
 e.step(e.action(0,np.zeros(7) if q is None else q-e.qpos()[idx],[g],cmd))
for i in range(10):tick()
print('settled',pose(),e.qpos()[idx])
log=[]; states=[];phase='navigate'
def save():
 log.append([phase,*pose()])
 states.append(e.qpos().copy())
save()
target=np.array([2.70081,-3.12679,.06506])
for i in range(650):
 x,y,h=pose()
 dx,dy,da=target-pose()
 da=(da+np.pi)%(2*np.pi)-np.pi
 c,s=np.cos(h),np.sin(h)
 v=np.array([dx*c+dy*s,-dx*s+dy*c])
 dist=np.linalg.norm(v)
 v*=min(.70/max(dist,1e-8),max(2,.35/max(dist,1e-8)))
 if dist<.005:v*=0
 w=np.sign(da)*min(.53,max(.09,2*abs(da))) if abs(da)>.006 else 0
 if i%40==0:print(i,pose(),v,w)
 if dist<.005 and w==0:break
 tick(np.r_[v,w]);save()
print('arrived',i,pose())
np.save(out/'states.npy',states)
json.dump(log,open(out/'steps.json','w'))
assert np.linalg.norm(pose()-target)<.012
for _ in range(5):
 tick(np.array([.24,-.25,-.09 if _==0 else 0.]));save()
def armseq():
 global phase
 g=-1
 for key in ['preplan','replan','reach0plan','reach1plan','reach2plan','close']+['pull%dplan'%i for i in range(1,9)]+['open']:
  phase=key
  if key in ('open','close'):
   g=1 if key=='close' else -1
   for _ in range(10):tick(g=g);save()
  else:
   points=json.load(open(d/(key+'.json')))['trajectory']
   ts=[0];qs=[e.qpos()[idx].copy()]
   for p in points[1:]:
    t=p['time_from_start'];ts.append((t['sec']+t['nanosec']*1e-9)*1.5)
    qs.append(np.array([p['positions'][k] for k in a['joints']]))
   for t in np.arange(.05,ts[-1]+1e-7,.05):
    j=min(np.searchsorted(ts,t),len(ts)-1)
    q=qs[j-1]+(qs[j]-qs[j-1])*((t-ts[j-1])/(ts[j]-ts[j-1]))
    tick(q=q,g=g);save()
   for _ in range(20):tick(q=qs[-1],g=g);save()
  print(key,len(log),pose().round(3),round(np.degrees(e.qpos()[50]),2))
 np.save(out/'all.npy',states);json.dump(log,open(out/'all.json','w'))
armseq()
assert abs(np.degrees(e.qpos()[50]))>50
import mujoco as mj
from PIL import Image
model=e._model
print('screen',model.vis.global_.offwidth,model.vis.global_.offheight)
model.vis.global_.offwidth=1280;model.vis.global_.offheight=720
data=mj.MjData(model)
renderer=mj.Renderer(model,height=720,width=1280)
opt=mj.MjvOption()
opt.geomgroup[0]=0
def shot(i,look,dist,az,el):
 data.qpos[:]=states[i]
 mj.mj_forward(model,data)
 cam=mj.MjvCamera();mj.mjv_defaultCamera(cam)
 cam.lookat[:]=look;cam.distance=dist;cam.azimuth=az;cam.elevation=el
 renderer.update_scene(data,camera=cam,scene_option=opt)
 return Image.fromarray(renderer.render())
import subprocess
from scipy.interpolate import PchipInterpolator
curve=PchipInterpolator([0,15,133,206,414,465,548,577,831,855,899],[0,0,112,351,850,950,1168,1178,1702,1712,1712])
def view(i):
 def smooth(x):
  t=np.clip(x,0.,1.);return t*t*(3-2*t)
 p=smooth((i-15)/190)
 f=smooth((i-290)/255)
 start=np.array([1.72,-2.39,.82,3.1,85.,-59.])
 mid=np.array([2.96,-3.0,.98,2.95,-34.,-20.])
 end=np.array([3.29,-2.99,1.19,1.65,-35.,-15.])
 v=start+(mid-start)*p+(end-mid)*f
 v[4]=85-119*smooth((i-15)/150)
 v[5]=-59+39*smooth((i-132)/80)+5*f
 v[4]-=f
 v[3]+=.24*np.sin(np.pi*np.clip((i-20)/220,0,1))**2
 return v[:3],*v[3:]

proc=subprocess.Popen(['ffmpeg','-loglevel','error','-y','-f','rawvideo','-pixel_format','rgb24','-video_size','1280x720','-framerate','30','-i','-','-pix_fmt','yuv420p','-vcodec','libx264','-crf','16','-movflags','+faststart',str(out/'kitchen.mp4')],stdin=subprocess.PIPE)
for j in range(900):
 i=int(round(float(curve(j))))
 im=shot(i,*view(j))
 if j%50==0: print(j,i);im.resize((448,252)).save(out/f'check{j}.jpg')
 proc.stdin.write(im.tobytes())
proc.stdin.close()
print('export',proc.wait())
renderer.close()
env.close()

