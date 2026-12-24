"""Render the complete recorded simulation. MuJoCo object IDs are used for the camera overlay."""
import sys,subprocess
from pathlib import Path
from target import *
frames=np.load('mission.npy')
times=frames[:,0]
def shot(cam,t):
    x,y=d.qpos[:2]
    if t<39:
        cam.lookat[:]=[x,y-.29,.84]
        cam.distance=3.1
        cam.azimuth=90
        cam.elevation=-39
    elif t<61:
        cam.lookat[:]=[.89,5.88,.74]
        cam.distance=4.55
        cam.azimuth=-90
        cam.elevation=-52
    elif t<78:
        cam.lookat[:]=[1.97,5.16,.85]
        cam.distance=3.22
        cam.azimuth=178
        cam.elevation=-18
    elif t<122:
        z=np.clip(min((t-91)/8,(121-t)/5),0,1)
        cam.lookat[:]=[x+.35+.16*z,y-.13,.93]
        cam.distance=2.75-.72*z
        cam.azimuth=107
        cam.elevation=-28
    elif t<167:
        cam.lookat[:]=[x+.28,y-.1,.84]
        cam.distance=3.35
        cam.azimuth=89
        cam.elevation=-76
    elif t<189:
        cam.lookat[:]=[8.55,4.59,.84]
        cam.distance=3.30
        cam.azimuth=174
        cam.elevation=-20
    elif t<213:
        cam.lookat[:]=[x+.08,y,.85]
        cam.distance=2.58
        cam.azimuth=90-41*np.clip((x-9.6)/1.3,0,1)
        cam.elevation=-39
    else:
        close=np.clip((y-8.39)/.78,0,1)
        cam.lookat[:]=[x+.20,y+.39,.83]
        cam.distance=3.05-.98*close
        cam.azimuth=111
        cam.elevation=-52
def pose(t):
    i=np.clip(np.searchsorted(times,t),1,len(times)-1)
    w=np.clip((t-times[i-1])/(times[i]-times[i-1]),0,1)
    d.qpos[:]=frames[i-1,1:]*(1-w)+frames[i,1:]*w
    mj.mj_normalizeQuat(m,d.qpos)
    mj.mj_forward(m,d)
stages=[
(0,4,'北卧室','从床边出发'),
(53,2,'北卧室','转向客厅'),
(64,2,'客厅入口','穿过双开门'),
(78,1,'前置相机','客厅餐桌上的书  ·  仿真标签'),
(85.7,2,'客厅','靠近餐桌'),
(99,1,'客厅','左手将书推至桌沿'),
(105,2,'客厅','调整抓取位置'),
(113,1,'客厅','右手夹住并提起书本'),
(122,4,'客厅','绕过餐桌'),
(171,2,'东卧室入口','携书穿过房门'),
(194,4,'东卧室','前往斗柜'),
(240,1,'东卧室','放下书本并松开夹爪'),
(250,2,'东卧室','收回双臂'),
(257,1,'东卧室','书本已放稳')]
def timeline():
    frames=[];filters=[]
    font='/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'
    for i,(t,rate,room,action) in enumerate(stages):
        end=stages[i+1][0] if i+1<len(stages) else times[-1]
        a=len(frames)
        frames.extend(np.linspace(t,end,round((end-t)*30/rate),endpoint=False))
        b=len(frames)-1
        label=f'{room}   /   {action}    {rate}×'
        filters.append(f"drawtext=fontfile={font}:text='{label}':fontsize=32:x=44:y=40:fontcolor=white:box=1:boxcolor=0x101c27@0.83:boxborderw=14:enable='between(n,{a},{b})'")
    filters.append(f"drawtext=fontfile={font}:text='G2    /    MuJoCo   离线仿真':fontsize=26:x=w-tw-44:y=43:fontcolor=white:box=1:boxcolor=0x101c27@0.78:boxborderw=12")
    return frames,','.join(filters)
def render():
    preview='--preview' in sys.argv
    W,H=(320,180) if preview else (1920,1080)
    m.vis.global_.offwidth=W
    m.vis.global_.offheight=H
    m.vis.quality.offsamples=0
    cam=mj.MjvCamera()
    opt=mj.MjvOption();opt.geomgroup[3]=0;opt.geomgroup[4]=1
    if preview:
        from PIL import Image
        shots=[170,173,179,182,187,191,194,198,199,204,210,212,213,219,226,230,235,239,241,243,244,246,248,251,256]
        imgs=[]
    else:
        shots,filters=timeline()
        path=Path('G2_three_rooms.mp4')
        tmp=path.with_suffix('.tmp.mp4')
        proc=subprocess.Popen(['ffmpeg','-hide_banner','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24','-s',f'{W}x{H}','-r','30','-i','-','-an','-vf',filters,'-c:v','libx264','-threads','8','-preset','veryfast','-crf','16','-pix_fmt','yuv420p','-movflags','+faststart',str(tmp)],stdin=subprocess.PIPE)
    with mj.Renderer(m,H,W) as r:
        for k,t in enumerate(shots):
            pose(t);shot(cam,t)
            if 78<=t<85.7:
                box=locate(r)
                if not box: raise RuntimeError(("target not visible",t))
                frame=r.render()
                n,x0,x1,y0,y1=box
                # Segmentation applies only to the recorded front view, not to the controller.
                x0=max(0,x0-W//100);x1=min(W-1,x1+W//100)
                y0=max(0,y0-W//100);y1=min(H-1,y1+W//100)
                for x,sx in ((x0,1),(x1,-1)):
                    for y,sy in ((y0,1),(y1,-1)):
                        for u,v in ((sx*(W//55),sy*(max(2,W//320))),(sx*(max(2,W//320)),sy*(W//55))):
                            frame[min(y,y+v):max(y,y+v),min(x,x+u):max(x,x+u)]=[41,255,210]
            else:
                r.update_scene(d,camera=cam,scene_option=opt)
                frame=r.render()
            if preview:imgs.append(frame.copy())
            else:
                proc.stdin.write(frame.tobytes())
                if k%600==0:print(k,len(shots),flush=True)
    if preview:
        Image.fromarray(np.vstack([np.hstack(imgs[i:i+5]) for i in range(0,len(shots),5)])).save('/tmp/demo3shots.jpg',quality=93)
    else:
        proc.stdin.close()
        if proc.wait():raise RuntimeError("Encoding failed")
        tmp.replace(path)
if __name__=='__main__':render()
