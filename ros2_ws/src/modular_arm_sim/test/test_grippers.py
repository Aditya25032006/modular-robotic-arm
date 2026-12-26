"""Dimensional checks use the generated SDF in metres."""
from pathlib import Path
import xml.etree.ElementTree as ET
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

root=Path(__file__).resolve().parents[1]
world=ET.parse(root/'worlds/pharma_cell.sdf')


def dimensions(link, name):
    v=link.find(f"visual[@name='{name}_visual']")
    p=np.fromstring(v.findtext('pose'),sep=' ')[:3]
    g=v.find('geometry')
    if g.find('box') is not None:
        size=np.fromstring(g.findtext('box/size'),sep=' ')
    else:
        diameter=2*float(g.findtext('cylinder/radius'))
        size=np.array([diameter,diameter,float(g.findtext('cylinder/length'))])
    return p,size/2


@pytest.mark.parametrize('model',['tool_flat','tool_round'])
def test_stroke_and_mount(model):
    tool=world.find(f".//model[@name='{model}']")
    assert float(tool.findtext("joint[@name='pinion_drive']/axis/limit/upper"))==.5
    for name,side in [('left',-1),('right',1)]:
        joint=tool.find(f"joint[@name='{name}_drive']")
        assert joint.findtext('parent')=='body' and joint.findtext('child')==name
        assert joint.findtext('axis/xyz')==f'{-side} 0 0'
        stroke=float(joint.findtext('axis/limit/upper'))
        assert stroke==.005
        link=tool.find(f"link[@name='{name}']")
        def connected(a,b):
            p,u=dimensions(link,a)
            q,v=dimensions(link,b)
            assert np.all(abs(p-q)<=u+v+1e-9)
        connected('runner','arm')
        connected('arm','crosshead')
        if model=='tool_flat':
            connected('crosshead','back')
            connected('back','pad')
            p,h=dimensions(link,'pad')
            assert abs(p[0])-h[0]-stroke==pytest.approx(.025)
        else:
            for j in ('0','1'):
                connected('crosshead','stem'+j)
                connected('stem'+j,'pad'+j)
                p,h=dimensions(link,'pad'+j)
                p[0]-=side*stroke
                assert np.linalg.norm(p[:2])-h[0]==pytest.approx(.025)


def test_pinion_sweep():
    fcl=pytest.importorskip('fcl')
    sys.path.insert(0,str(root/'tools'))
    from check_dock_trace import parts
    tools=parts('tool_round')
    gear=tools['pinion_pinion'][0]
    for travel in np.linspace(0,5,101):
        rot=Rotation.from_rotvec([0,0,travel/10]).as_matrix()
        gear.setTransform(fcl.Transform(rot,np.zeros(3)))
        for key,sign in [('left_rack',1),('right_rack',-1)]:
            rack=tools[key][0]
            rack.setTransform(fcl.Transform(np.eye(3),[sign*travel,0,0]))
            assert not fcl.collide(rack,gear,fcl.CollisionRequest(),fcl.CollisionResult())
