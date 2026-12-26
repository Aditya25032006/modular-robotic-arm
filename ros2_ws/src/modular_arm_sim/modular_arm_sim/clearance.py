"""Conservative axis-aligned checks of transformed part bounds against the tray."""
from pathlib import Path
import itertools
import xml.etree.ElementTree as ET
import numpy as np
from .kinematics import vector, transform, Rotation

def corners(lo,hi):
    return np.array(list(itertools.product(*zip(lo,hi))))

class TrayGuard:
    def __init__(self, urdf, kin):
        self.kin=kin
        self.parts=[]
        arm=ET.parse(urdf)
        root=Path(urdf).parents[1]
        world=ET.parse(root/'worlds/pharma_cell.sdf')
        tray=world.find(".//model[@name='packing_box']")
        origin=np.fromstring(tray.findtext('pose'),sep=' ')[:3]
        self.walls=[]
        for c in tray.findall('link/collision'):
            pos=origin+np.fromstring(c.findtext('pose'),sep=' ')[:3]
            half=np.fromstring(c.findtext('geometry/box/size'),sep=' ')/2
            self.walls.append([pos-half,pos+half])
        self.walls=np.array(self.walls)
        for i,(joint,_,_) in enumerate(kin.chain[:-1]):
            child=arm.find(f"joint[@name='{joint}']/child").get('link')
            for v in arm.findall(f"link[@name='{child}']/visual"):
                mesh=v.find('geometry/mesh')
                if mesh is None:continue
                path=root/'meshes'/Path(mesh.get('filename')).name
                if not path.exists():path=root/'description/meshes'/path.name
                raw=np.fromfile(path,dtype='3f4,(3,3)f4,u2',offset=84)['f1'].reshape(-1,3)
                scale=vector(mesh,'scale','1 1 1')
                pts=corners(raw.min(0)*scale,raw.max(0)*scale)
                org=v.find('origin')
                t=transform(vector(org,'xyz','0 0 0'),vector(org,'rpy','0 0 0'))
                self.parts.append((i,path.name,pts@t[:3,:3].T+t[:3,3]))
        # Full housing and both types of pad in the unrolled wrist frame.
        self.parts.append((4,'coupling',corners([-.041,-.036,-.118],[.041,.036,-.06])))
        self.parts.append((4,'fingers',corners([-.036,-.018,-.133],[.036,.018,-.107])))
        self.ids=np.array([a for a,b,c in self.parts])
        self.local=np.stack([c for a,b,c in self.parts])

    def check(self, q, attached):
        pose=transform(self.kin.base,[0,0,0])
        frames=[]
        for angle,(_,origin,axis) in zip(q,self.kin.chain):
            pose=pose@origin
            pose[:3,:3]=pose[:3,:3]@Rotation.from_rotvec(axis*angle).as_matrix()
            frames.append(pose)
        t=np.stack(frames)[self.ids]
        pts=self.local@t[:,:3,:3].transpose(0,2,1)+t[:,None,:3,3]
        if not attached:
            pts=pts[:-2]
        elif attached=='tool_round':
            pts[-1]=corners([-.036,-.018,-.163],[.036,.018,-.107])@t[-1,:3,:3].T+t[-1,:3,3]
        lo,hi=pts.min(1),pts.max(1)
        gaps=np.maximum(self.walls[:,0]-hi[:,None],lo[:,None]-self.walls[:,1]).max(2)
        if gaps.min()<0.001:
            i,j=np.unravel_index(gaps.argmin(),gaps.shape)
            raise ValueError(f'Tray clearance too small for {self.parts[i][1]} near wall {j}: {gaps.min()*1000:.2f} mm')
        return gaps.min()

    def validate(self, start, path, tool):
        minimum=float('inf')
        for end in path:
            n=max(1,int(np.ceil(np.max(abs(end-start))/.01)))
            for q in np.linspace(start,end,n+1):
                minimum=min(minimum,self.check(q,tool))
            start=end
        return minimum
