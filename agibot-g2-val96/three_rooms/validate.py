import numpy as np,mujoco as mj
m=mj.MjModel.from_xml_path("val96.xml")
d=mj.MjData(m)
frames=np.load('mission.npy')
def ids(n):
 b=m.body(n);return list(range(b.geomadr[0],b.geomadr[0]+b.geomnum[0]))
def verts(i):
 a=m.geom_dataid[i];return m.mesh_vert[m.mesh_vertadr[a]:m.mesh_vertadr[a]+m.mesh_vertnum[a]]@d.geom_xmat[i].reshape(3,3).T+d.geom_xpos[i]
d.qpos[:]=frames[100,1:];mj.mj_forward(m,d)
robot=[i for i in range(m.ngeom) if m.body_rootid[m.geom_bodyid[i]]==1 and (m.geom_dataid[i]>=0 or m.geom_contype[i])]
env=[i for i in range(m.ngeom) if m.body_rootid[m.geom_bodyid[i]]!=1 and m.geom_contype[i] and (m.geom_bodyid[i] or m.geom_group[i]==4)]
pairs=[(i,j) for i in robot for j in env]+[(i,j) for i in robot for j in ids('Book_6')]+[(i,j) for i in robot if 10<=m.geom_bodyid[i]<=29 and m.geom_bodyid[i] not in (19,20) for j in robot if m.geom_bodyid[j]<=7 or (m.geom_bodyid[i]<19 and 19<=m.geom_bodyid[j]<=29)]
a,b=np.array(pairs).T
hits={}
def box_distance(i,j):
    # Separating-axis test for oriented boxes. Generic closest-point queries
    # can return a spurious deep penetration for nearly coincident faces.
    U=d.geom_xmat[i].reshape(3,3).T
    V=d.geom_xmat[j].reshape(3,3).T
    axes=np.vstack((U,V,np.cross(U[:,None,:],V[None,:,:]).reshape(9,3)))
    norm=np.linalg.norm(axes,axis=1)
    axes=axes[norm>1e-8]/norm[norm>1e-8,None]
    return np.max(abs(axes@(d.geom_xpos[i]-d.geom_xpos[j]))-
                  abs(axes@U.T)@m.geom_size[i]-abs(axes@V.T)@m.geom_size[j])
for fr in frames:
 d.qpos[:]=fr[1:];mj.mj_fwdPosition(m,d)
 check=np.sum((d.geom_xpos[a]-d.geom_xpos[b])**2,axis=1)<(m.geom_rbound[a]+m.geom_rbound[b])**2
 for i,j in zip(a[check],b[check]):
    dist=mj.mj_geomDistance(m,d,i,j,.001,None)
    if dist<0 and m.geom_type[i]==m.geom_type[j]==mj.mjtGeom.mjGEOM_BOX:
        dist=box_distance(i,j)
    key=(m.body(m.geom_bodyid[i]).name,m.body(m.geom_bodyid[j]).name)
    if dist<hits.get(key,(0,0))[0]:hits[key]=(round(dist,5),round(fr[0],2))
for k,v in sorted(hits.items(),key=lambda a:a[1]):print(k,v)
for (a,b),(depth,t) in hits.items():
    assert a.startswith('gripper_') and b=='Book_6' and depth>-.003,(a,b,depth,t)
from books import room_at
assert room_at(*frames[0,1:4])=='北卧室'
assert room_at(*d.body('Book_6').xpos)=='东卧室'
print(len(frames),'frames',frames[-1,0], 'seconds',np.linalg.norm(np.diff(frames[:,1:3],axis=0),axis=1).sum(),'m')
