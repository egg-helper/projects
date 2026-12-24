"""Offline val-96 closed-loop approach to the living room book. No grasp."""
import math
import numpy as np
import mujoco as mj
from books import catalog, lookup

from pathlib import Path
root = Path(__file__).resolve().parent
m=mj.MjModel.from_xml_path(str(root/'val96.xml'))
d=mj.MjData(m)
mj.mj_resetDataKeyframe(m,d,0)
mj.mj_forward(m,d)
pos={}
wheels=[]
for i in range(m.nu):
    j=m.actuator_trnid[i,0]
    if m.actuator_biasprm[i,1]:
        pos[m.joint(j).name]=i
        d.ctrl[i]=d.qpos[m.jnt_qposadr[j]]
    if 'chassis' in m.actuator(i).name and 'joint2' in m.actuator(i).name:
        steer=m.joint(j-1)
        assert steer.name.endswith('joint1')
        wheels.append((i,pos[steer.name],*m.body(steer.bodyid[0]).pos[:2]))

def drive(v,w):
    for motor,steer,x,y in wheels:
        a,b=v[0]-w*y,v[1]+w*x
        speed=math.hypot(a,b)
        if speed<1e-6:
            d.ctrl[motor]=0
            continue
        angle=math.atan2(b,a)
        delta,k=min((abs(angle+k*math.pi-d.actuator_length[steer]),k)
                    for k in range(-2,3) if abs(angle+k*math.pi)<2.96)
        d.ctrl[steer]=angle+k*math.pi
        d.ctrl[motor]=(-1)**k*speed/.07 if delta<.15 else 0

def advance(n):
    for _ in range(n):
        mj.mj_step(m,d)
        bodies=m.geom_bodyid[d.contact.geom]
        for a,b in bodies[np.any((m.body_rootid[bodies]==1),axis=1)]:
            if m.body_rootid[a]!=1 and m.body_rootid[b]!=1:
                continue
            if 0 in (a,b) and 'wheel' in m.body(max(a,b)).name:
                continue
            raise RuntimeError((d.time,m.body(a).name,m.body(b).name))

from books import room_at
# Initialize only the independent episode, facing south next to the bed.
# Start with the bathroom double doors nearly closed, leaving the living room passage clear.
for leaf in (0,2): d.joint(f"hinge_48_{leaf}").qpos[0]=1.47
d.qpos[:2]=[1.365,11.52]
d.qpos[3:7]=[2**-.5,0,0,-2**-.5]
mj.mj_forward(m,d)
advance(500)
assert room_at(*d.qpos[:3])=='北卧室'
rows=lookup(catalog()[1],"客厅餐桌上的书")
assert len(rows)==1 and rows[0][4] and rows[0][0]=="Book_6"
book=d.body(rows[0][0]).xpos.copy()
assert room_at(*book)=='客厅'
goal=book[:2]-[.663171,0]
arms=[pos['idx21_arm_l_joint1'],pos['idx61_arm_r_joint1']]
home=d.ctrl[arms].copy()
for s in np.linspace(0,1,150):
    d.ctrl[arms]=home+np.array([-.65,.65])*s*s*(3-2*s)
    advance(10)
distance=0.
def travel(x,y,angle):
    global distance
    for i in range(1200):
        R=d.body('base_link').xmat.reshape(3,3)
        delta=R[:2,:2].T@([x,y]-d.qpos[:2])
        yaw=math.atan2(R[1,0],R[0,0])
        dist=np.linalg.norm(delta)
        if dist<.002 and abs(angle-yaw)<.002: break
        drive(delta*min(1.7,.15/max(dist,1e-8)),np.clip(2*(angle-yaw),-.245,.245))
        prev=d.qpos[:2].copy()
        advance(50)
        distance+=np.linalg.norm(d.qpos[:2]-prev)
    else: raise RuntimeError((x,y,d.qpos[:2],yaw))
    drive((0,0),0.)
    advance(300)
    print(round(d.time,2),room_at(*d.qpos[:3]),d.qpos[:2],math.degrees(yaw),distance,flush=True)

south=-math.pi/2
travel(1.365,8.45,south)
travel(.56,7.13,south)
travel(.56,5.20,south)
travel(.56,5.16,0)
travel(2.71,5.16,0)
travel(*goal,0)
advance(1200)
assert np.linalg.norm(d.qpos[:2]-goal)<.005
assert np.linalg.norm(d.qvel[:2])<.002
assert np.linalg.norm(d.body('Book_6').xpos-book)<.001
print('PASS',distance,d.qpos[:2],np.linalg.norm(d.qpos[:2]-goal))
