import numpy as np,mujoco as mj
from pathlib import Path
xml=Path('val96.xml').read_text().replace('<body name="base_link"', '<body name="base_link"',1)
import xml.etree.ElementTree as E
root=E.fromstring(xml)
E.SubElement(root.find(".//body[@name='base_link']"),'camera',name='front',pos='.48 0 1.38',xyaxes='0 -1 0 .39 0 .92',fovy='65')
m=mj.MjModel.from_xml_string(E.tostring(root,encoding='unicode'))
d=mj.MjData(m)
opt=mj.MjvOption();opt.geomgroup[3]=0;opt.geomgroup[4]=1
def locate(r):
    r.update_scene(d,camera='front',scene_option=opt)
    r.enable_segmentation_rendering()
    idx=r.render()
    r.disable_segmentation_rendering()
    pixels=np.isin(idx[:,:,0],np.flatnonzero(m.geom_bodyid==m.body("Book_6").id)) & (idx[:,:,1]==mj.mjtObj.mjOBJ_GEOM)
    y,x=np.where(pixels)
    return (len(x),x.min(),x.max(),y.min(),y.max()) if len(x)>0 else None
