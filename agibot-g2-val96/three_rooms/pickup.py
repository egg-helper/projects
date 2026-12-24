"""Run the existing offline approach once, then continue on the same MuJoCo state.
The IK seeds are solver guesses only. Only actuator targets drive the robot.
This trajectory is specific to Book_6 in the default val-96 layout.
"""
from long_approach import m,d,advance,book as initial
from grasp_contact import pinched_body
import mujoco as mj, numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
ik=mj.MjData(m)
book=d.body('Book_6')
def select(side):
    global arm,act,bounds,palm,wrist,rot,drive
    left=side=='l'
    arm=np.arange(7)+(12 if left else 21)
    act=np.arange(7)+(24 if left else 31)
    drive=52 if left else 53
    bounds=m.jnt_range[m.actuator_trnid[act,0]].T
    palm=d.body('gripper_'+side+'_base_link')
    wrist=ik.body(palm.id)
    rot=Rotation.from_euler('y',-.6).as_matrix()@np.diag([1,-1,-1]) if left else np.array([[0,0,1],[0,1,0],[-1,0,0]])
def solve(target,seed=None):
    ik.qpos[:]=d.qpos
    if seed is None: seed=d.qpos[arm].copy()
    def residual(a):
        ik.qpos[arm]=a
        mj.mj_kinematics(m,ik)
        return np.r_[wrist.xpos-target,Rotation.from_matrix(wrist.xmat.reshape(3,3)@rot.T).as_rotvec()*.3,.001*(a-seed)]
    sol=least_squares(residual,np.clip(seed,*bounds),bounds=bounds,max_nfev=20)
    assert sol.cost<1e-5, sol.cost
    return sol.x
def pose(target,seed):
    q=solve(target,np.array(seed)) if target is not None else np.array(seed)
    print("joint target",q.round(3))
    start=d.ctrl[act].copy()
    for s in np.linspace(0,1,400):
        d.ctrl[act]=start+(q-start)*s*s*(3-2*s)
        advance(10)
    advance(300)
select("r")
pose(None,[-2.006,-1.395,1.30,-1.874,1.195,-.016,1.56])
select("l")
pose([4.38,4.719,1.02],[-.67,-1.9,1.211,-.683,1.632,-.479,.429])
select('l')
def report():
    print(f'{d.time:.2f}s',book.xpos.round(4),'right pads:',pinched_body(m,d,'r'))

assert np.linalg.norm(book.xpos-initial)<.001
mj.mj_step(m,d,nstep=600)
report()
def move(x,z,y=4.719):
    start=d.ctrl[act].copy()
    origin=palm.xpos.copy()
    for s in np.linspace(0,1,31)[1:]:
        target=solve(origin+(np.array([x,y,z])-origin)*s*s*(3-2*s))
        for a in np.linspace(0,1,6)[1:]:
            d.ctrl[act]=start+(target-start)*a
            mj.mj_step(m,d,nstep=6)
        start=target
    mj.mj_step(m,d,nstep=200)
    report()
def grip(val):
    for q in np.linspace(d.ctrl[drive],val,80):
        d.ctrl[drive]=q
        mj.mj_step(m,d,nstep=5)
    mj.mj_step(m,d,nstep=200)
    report()
move(4.36,.934)
move(4.17,.934)
move(4.17,1.17)
assert .14 < initial[0]-book.xpos[0] < .19
assert abs(initial[2]-book.xpos[2])<.002
from long_approach import drive as base_drive
for _ in range(110):
    rem=5.06-d.qpos[1]
    if rem<.003:break
    base_drive(np.array([0.,min(.13,1.7*rem)]),0.)
    advance(50)
base_drive(np.zeros(2),0.)
advance(400)
print('shift',d.qpos[:3])
select('r')
pose([3.795,4.70,.77],[-2.224,-.913,1.375,-1.616,2.232,-.182,1.239])
select('r')
report()
move(3.81,.768,4.70)
move(3.903,.768,4.70)
grip(.023)
assert pinched_body(m,d,'r')==book.name
move(3.903,.88,4.70)
lifted=book.xpos.copy()
assert lifted[2]-initial[2]>.10
assert pinched_body(m,d,'r')==book.name
max_drift=0.
for _ in range(round(2/m.opt.timestep)):
    mj.mj_step(m,d)
    assert pinched_body(m,d,'r')==book.name, d.time
    max_drift=max(max_drift,np.linalg.norm(book.xpos-lifted))
    assert max_drift<.003
report()
print(f'PASS lift {(lifted[2]-initial[2])*100:.2f} cm, 2s hold, max drift {1000*max_drift:.2f} mm')
