"""Offline continuous Book_6 transfer, living room to east bedroom. Importing the pickup script runs it first. Fixed waypoints for val-96, no release."""
from pickup import m,d,book,select,move,pinched_body
from long_approach import wheels
import numpy as np
import math
select('r')
move(3.903,.98,4.70)
select('l')
move(4.11,1.17,5.06)
move(4.09,1.17,5.06)
print('base',d.qpos[:3], 'book',book.xpos,pinched_body(m,d,'r'))
import mujoco as mj
from books import room_at
clearance=float('inf')
start=d.qpos[:2].copy()
distance=0.
# The base is rounded. Use its convex mesh in the turn, where a rectangular
# world-axis bounding box includes empty space at all four corners.
base_geom=m.body('base_link').geomadr[0]
nearby=[m.body(k).geomadr[0] for k in ('Chair_24','Dresser_81','DiningTable_39','DiningTable_41','GarbageBag_92')]
nearby.extend(np.flatnonzero(m.geom_group==4))
def monitor():
    global clearance,start,distance
    p=d.qpos[:2]
    distance+=np.linalg.norm(p-start)
    start=p.copy()
    for g in nearby:
        gap=mj.mj_geomDistance(m,d,base_geom,g,.12,None)
        clearance=min(clearance,gap)
        if gap<=0:raise RuntimeError(('base contact',p,g,gap))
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

def tick():
    mj.mj_step(m,d,nstep=10)
    monitor()
    if pinched_body(m,d,'r')!=book.name:
        raise RuntimeError(('dropped',d.time,book.xpos,d.qpos[:2]))
    bodies=m.geom_bodyid[d.contact.geom]
    for a,b in bodies[np.any((m.body_rootid[bodies]==1) | (bodies==book.id),axis=1)]:
        if book.id in (a,b) and not any(m.body(int(j)).name.startswith("gripper_r_") for j in (a,b)): raise RuntimeError("book contacted environment")
        if m.body_rootid[a]!=1 and m.body_rootid[b]!=1:continue
        if 0 in (a,b) and 'wheel' in m.body(max(a,b)).name:continue
        if book.id in (a,b):continue
        raise RuntimeError((d.qpos[:2],m.body(a).name,m.body(b).name))
def aim(x,y,angle):
    for i in range(1100):
        R=d.body('base_link').xmat.reshape(3,3)
        delta=R[:2,:2].T@([x,y]-d.qpos[:2])
        yaw=math.atan2(R[1,0],R[0,0])
        dist=np.linalg.norm(delta)
        if dist<.003 and abs(yaw-angle)<.003: break
        drive(delta*min(1.9,.14/max(dist,1e-8)),np.clip(2*(angle-yaw),-.245,.245))
        for _ in range(5):tick()
    else:raise RuntimeError((d.qpos[:2],yaw))
    drive((0,0),0)
    for _ in range(30):tick()
    print(round(d.time,2),d.qpos[:2],book.xpos,yaw)
def snap(label):
    spec=mj.mjtState.mjSTATE_INTEGRATION
    state=np.zeros(mj.mj_stateSize(m,spec))
    mj.mj_getState(m,d,state,spec)
    np.save(label+'.npy',state)
snap('loaded')
aim(3.50,3.12,0)
aim(6.25,3.12,0)
aim(6.50,4.60,0)
aim(9.45,4.60,0)
snap('east')
aim(10.99,5.85,0)
aim(11.23,6.48,math.pi/2)
aim(11.23,9.21,math.pi/2)
snap('arrival')
