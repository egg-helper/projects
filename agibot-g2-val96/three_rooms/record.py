"""Regenerate the offline replay after a successful end-to-end run."""
from pathlib import Path
import mujoco as mj
import numpy as np
step=mj.mj_step
frames=[]
def record(m,d,nstep=1):
    if not frames:frames.append(np.r_[d.time,d.qpos])
    while nstep:
        k=min(nstep,25)
        step(m,d,nstep=k)
        nstep-=k
        if d.time-frames[-1][0]>=.02399:frames.append(np.r_[d.time,d.qpos])
mj.mj_step=record
try:
    import deliver
finally:
    mj.mj_step=step
np.save('mission.tmp.npy',frames)
Path('mission.tmp.npy').replace('mission.npy')
