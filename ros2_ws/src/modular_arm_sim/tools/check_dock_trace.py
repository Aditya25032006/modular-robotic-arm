"""Check recorded Gazebo tool poses against the actual R1 visual triangles.

Input is the name, ID, position and orientation lines for each tool in the
Gazebo pose/info stream. Coordinates are converted from metres to mm.
"""
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import fcl
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
WORLD = ET.parse(ROOT/'worlds/pharma_cell.sdf')


def parts(model):
    out = {}
    for link in WORLD.findall(f".//model[@name='{model}']/link"):
      for v in link.findall("visual"):
        uri = v.findtext('geometry/mesh/uri')
        if uri:
            file = ROOT/'description/meshes'/Path(uri).name
            tris = np.fromfile(file, dtype='3f4,(3,3)f4,u2', offset=84)['f1']
            vertices = tris.reshape(-1,3).astype(float)
            shape = fcl.BVHModel()
            shape.beginModel(len(tris), len(vertices))
            shape.addSubModel(vertices, np.arange(len(vertices)).reshape(-1,3))
            shape.endModel()
        elif v.find('geometry/box') is not None:
            shape = fcl.Box(*np.fromstring(v.findtext('geometry/box/size'), sep=' ')*1000)
        else:
            shape = fcl.Cylinder(float(v.findtext('geometry/cylinder/radius'))*1000,
                                 float(v.findtext('geometry/cylinder/length'))*1000)
        offset = np.fromstring(v.findtext('pose','0 0 0 0 0 0'), sep=' ')
        assert not offset[3:].any(), 'Expected aligned visuals'
        out[link.get("name")+"_"+v.get("name")] = (fcl.CollisionObject(shape), offset[:3]*1000)
    return out


def audit(name, poses):
    dock = parts(name+'_dock')
    tool = parts(name)
    pose = np.fromstring(WORLD.findtext(f".//model[@name='{name}_dock']/pose"), sep=' ')
    inv = Rotation.from_euler('xyz',pose[3:]).inv()
    xyz = inv.apply(poses[:,:3]-pose[:3])*1000
    rotations = (inv*Rotation.from_quat(poses[:,3:])).as_matrix()
    # R1 extends to 85 mm radially and 80 mm laterally. No part of
    # either tool is more than 100 mm from its reference point.
    nearby = np.flatnonzero((np.abs(xyz)<[190,185,205]).all(axis=1))
    distinct = np.sort(nearby[np.unique(poses[nearby],axis=0,return_index=True)[1]])
    hits = []
    touching = 0
    for i in distinct:
        p = xyz[i]
        for n,(o,t) in tool.items():
            o.setTransform(fcl.Transform(rotations[i],p+rotations[i]@t))
            for m,(d,_) in dock.items():
                if not fcl.collide(o,d,fcl.CollisionRequest(),fcl.CollisionResult()):
                    continue
                if np.linalg.norm(p-[-7.5,0,0])<.15 and m.startswith(('body_cradle','body_dock_post')):
                    touching += 1
                else:
                    hits.append((i,n,m,p.round(3)))
    print(name,len(poses),'samples,',len(distinct),'distinct poses near dock,',
          touching,'seated contact pairs,',len(hits),'other intersections')
    if hits:
        print(hits[0],hits[-1])
    print('local start/end (mm)',xyz[[0,-1]].round(3).tolist())
    seat = np.array([-7.5, 0.006, 0.05])
    offset = np.linalg.norm(xyz-seat,axis=1)
    if max(offset[0],offset[-1])>.15 or np.max(abs(xyz[:,1]))<150:
        raise ValueError(f'{name} trace must start and finish seated and include a turn')
    tail = offset[np.flatnonzero(offset>1.)[-1]+1:]
    print('final offset from seat (mm)',round(offset[-1],4))
    if len(tail)<30 or np.max(tail[-30:])>.15:
        raise ValueError('Insufficient settled samples at the end of the exchange')
    for h in (5,50,100):
        crossing = np.where((xyz[:-1,2]-h)*(xyz[1:,2]-h)<0)[0]
        crossing = crossing[np.abs(xyz[crossing,1])<5.]
        print(h,'mm crossings',xyz[crossing].round(2).tolist())
        if len(crossing)!=2 or np.max(np.linalg.norm(xyz[crossing,:2]-seat[:2],axis=1))>.25:
            raise ValueError('Expected one vertical pickup and one return')
    return len(hits)


if __name__=='__main__':
    data = {'tool_flat':[], 'tool_round':[]}
    with open(sys.argv[1]) as trace:
        for line in trace:
            if 'name:' in line:
                name = line.split('"')[1]
                values = []
            elif line.strip()[:2] in ('x:','y:','z:','w:'):
                values.append(float(line.split()[1]))
                if len(values)==7:
                    data[name].append(values)
    sys.exit(int(sum(audit(k,np.array(v)) for k,v in data.items())>0))
