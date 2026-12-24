"""Continue the offline val-96 carry run, depositing Book_6 on Dresser_80."""
import carry as trip
from carry import d,m,book,drive,tick,np,math,select,move,pinched_body
import pickup as ctl
import mujoco as mj

table=m.body('Dresser_80')
center=d.body(table.id).xpos.copy()
half=m.geom_size[table.geomadr[0]]
edge=center[1]-half[1]
top=center[2]+half[2]
select('r')
print('edge',edge,'top',top,'palm',ctl.palm.xpos,book.xpos)
other={k:d.body(k).xpos.copy() for k in ('Bowl_14','RemoteControl_131','Statue_151','HousePlant_95','Book_7')}
def supported():
    return any(set(m.geom_bodyid[c.geom])=={book.id,table.id} for c in d.contact)

def step(n):
    for _ in range(n):
        mj.mj_step(m,d)
        bodies=m.geom_bodyid[d.contact.geom]
        for a,b in bodies[np.any((m.body_rootid[bodies]==1) | (bodies==book.id),axis=1)]:
            if book.id in (a,b):
                if table.id in (a,b) or any(m.body(j).name.startswith('gripper_r_') for j in (a,b)):continue
                raise RuntimeError(('unexpected book contact',a,b))
            if m.body_rootid[a]!=1 and m.body_rootid[b]!=1:continue
            if 0 in (a,b) and 'wheel' in m.body(max(a,b)).name:continue
            raise RuntimeError((d.time,m.body(a).name,m.body(b).name))

def shift(x,z,y):
    start=d.ctrl[ctl.act].copy()
    origin=ctl.palm.xpos.copy()
    for s in np.linspace(0,1,31)[1:]:
        target=ctl.solve(origin+(np.array([y,x,z])-origin)*s*s*(3-2*s))
        for a in np.linspace(0,1,6)[1:]:
            d.ctrl[ctl.act]=start+(target-start)*a
            step(6)
        start=target
    step(200)

def grip(value):
    for q in np.linspace(d.ctrl[ctl.drive],value,80):
        d.ctrl[ctl.drive]=q
        step(5)
    step(200)
ctl.rot=np.array([[0,-1,0],[1,0,0],[0,0,1]])@ctl.rot
y=book.xpos[0]
offset=book.xpos-ctl.palm.xpos
x=edge+.026-offset[1]
z=top+m.geom_size[m.body(book.id).geomadr[0],2]-offset[2]
v=y-offset[0]+.005
shift(x,.97,v)
shift(x,z,v)
assert supported() and pinched_body(m,d,"r")==book.name
grip(0)
assert supported() and pinched_body(m,d,"r") is None
shift(x-.105,z,v)
grip(.023)
shift(x-.105,top+.029,v)
shift(x+.045,top+.029,v)
shift(x+.045,.90,v)
# Fold away from the table with smooth position targets.
def retract(side,target):
    select(side)
    start=d.ctrl[ctl.act].copy()
    for s in np.linspace(0,1,400):
        d.ctrl[ctl.act]=start+(np.array(target)-start)*s*s*(3-2*s)
        step(10)
    print(side,ctl.palm.xpos)
retract('r',[-2.22,-.913,1.375,-1.616,2.232,-.182,1.239])
select('l')
retract('l',[-1.6,-1.25,.65,-2.12,.93,-.89,-.4])
p=book.xpos.copy()
step(2000)
assert supported() and pinched_body(m,d,'r') is None
drift=np.linalg.norm(book.xpos-p)
assert drift<.001
extent=abs(book.xmat.reshape(3,3))@m.geom_size[m.body(book.id).geomadr[0]]
margin=half[:2]-abs(book.xpos[:2]-center[:2])-extent[:2]
assert min(margin)>.01
movement=max(np.linalg.norm(d.body(k).xpos-pos) for k,pos in other.items())
assert movement<.002
print('PASS Book_6',book.xpos,'time',d.time,'edge margins',margin,'2s drift',drift,'other movement',movement)
