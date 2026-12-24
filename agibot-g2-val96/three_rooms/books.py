"""Read-only val-96 book lookup using simulator labels and world coordinates."""
import json
import sys
import time
from pathlib import Path

import mujoco as mj
import numpy as np

root = Path(__file__).resolve().parent
rooms = json.loads((Path.home()/'projects/procthor-candidates/val-96.json').read_text())['rooms']
labels = {'2':'厨房','3':'卫生间','4':'客厅','5':'东卧室','6':'北卧室'}
tables = {'DiningTable':'餐桌','Desk':'书桌','SideTable':'边桌','Dresser':'斗柜'}
anchors = {'苹果':'Apple','杯':'Cup','碗':'Bowl'}


def room_at(x,y,z):
    for room in rooms:
        poly = [(v['x'],v['z']) for v in room['floorPolygon']]
        inside = False
        for (a,b),(c,e) in zip(poly,poly[1:]+poly[:1]):
            if (b>y)!=(e>y) and x < a+(y-b)*(c-a)/(e-b):
                inside = not inside
        if inside:
            return labels[room['id'].split('|')[-1]]
    return '未知'


def catalog():
    m = mj.MjModel.from_xml_path(str(root/'val96.xml'))
    d = mj.MjData(m)
    live = root/'.q.live'
    if live.exists() and 0 <= time.time()-live.stat().st_mtime < 5:
        d.qpos[:] = np.fromfile(live,dtype=np.float64).reshape(m.nq)
        source = '在线快照'
    else:
        mj.mj_resetDataKeyframe(m,d,0)
        source = '初始场景'
    mj.mj_forward(m,d)
    names = json.loads((root/'objects-map.json').read_text())
    def support(name):
        p = d.body(name).xpos
        bottom = p[2]-abs(d.body(name).xmat.reshape(3,3)[2])@m.geom_size[m.body(name).geomadr[0]]
        for key in names:
            kind = key.split('_')[0]
            if kind not in tables:
                continue
            center = d.body(key).xpos
            half = m.geom_size[m.body(key).geomadr[0]]
            if np.all(abs(p[:2]-center[:2])<=half[:2]) and abs(bottom-center[2]-half[2])<.025:
                return tables[kind]
        return '支撑未知'
    rows = []
    for name in names:
        if not name.startswith('Book_'):
            continue
        p = d.body(name).xpos
        room = room_at(*p)
        near = {}
        for word,kind in anchors.items():
            for other in names:
                if not other.startswith(kind+'_'):
                    continue
                q = d.body(other).xpos
                dist = np.linalg.norm(q-p)
                if dist<=.65 and room_at(*q)==room:
                    near[word] = min(near.get(word,1.),float(dist))
        rows.append((name, room, support(name), near, bool(m.body(name).jntnum[0]),p.round(3).tolist()))
    return source,rows


def lookup(rows,query):
    # Reject unknown qualifiers instead of silently choosing the only remaining book.
    rest = query
    for word in [*labels.values(),'卧室',*tables.values(),*anchors,'旁边','附近','旁','上的','上','的','书本','书','子',' ']:
        rest = rest.replace(word,'')
    if rest or '书' not in query:
        raise ValueError('仅支持书本、房间、桌子和苹果/杯子/碗附近的条件')
    return [row for row in rows if
            all(k not in query or k in row[1] for k in [*labels.values(),'卧室']) and
            all(k not in query or k==row[2] for k in tables.values()) and
            all(k not in query or k in row[3] for k in anchors)]


if __name__ == '__main__':
    source,rows = catalog()
    print(source,'· 仿真标签与几何规则 · world (m)')
    found = lookup(rows,''.join(sys.argv[1:]) or '书')
    for name,room,table,near,movable,xyz in found:
        print(name,room,table,'可移动' if movable else '固定',xyz,
              ' '.join(f'{word} {dist:.2f}m' for word,dist in near.items()))
    if len(found)==1 and found[0][4]:
        print('唯一可移动目标',found[0][0])
    elif len(found)>1:
        print('多个候选，请补充房间、桌子或附近物品')
    else:
        print('没有符合条件的可移动目标')
