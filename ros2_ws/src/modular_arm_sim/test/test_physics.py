from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
from xml.etree import ElementTree as ET
from modular_arm_sim.clearance import TrayGuard
from modular_arm_sim.kinematics import ArmKinematics
from modular_arm_sim.docking import DOCKS, loaded_path, parked, LIFT

root = Path(__file__).resolve().parents[1]
urdf = root/'description/desktop.urdf'
kin = ArmKinematics(urdf)
guard = TrayGuard(urdf,kin)

def test_reject_wall_entry():
    q = kin.solve([.2,.054,.029],np.zeros(5))
    with pytest.raises(ValueError,match='Tray clearance'):
        guard.check(kin.align_flat(q,0),'tool_flat')

def test_dynamic_attachments():
    w=ET.parse(root/'worlds/pharma_cell.sdf')
    assert w.find(".//plugin[@name='CellLock']") is not None
    for name in ['block_1','block_2','cylinder_1','tool_flat','tool_round']:
        m=w.find(f".//model[@name='{name}']")
        assert m.findtext('static')=='false'
        assert m.find('link/collision') is not None
        assert float(m.findtext('link/inertial/mass'))>0
        assert m.findtext('link/gravity')==('false' if name.startswith('tool') else 'true')

@pytest.mark.parametrize('file,extent',[('carton',[100,50,20]),('vial',[50,50,150]),('chassis',[320,100,63])])
def test_cad_scale(file, extent):
    v=np.fromfile(root/'description/meshes'/f'sc_{file}.stl',dtype='3f4,(3,3)f4,u2',offset=84)['f1'].reshape(-1,3)
    assert np.allclose(np.ptp(v,axis=0),extent,atol=.04)

def test_guarded_path():
    frames=np.loadtxt(root/'config/swap.csv',delimiter=',')
    seed=np.zeros(5)
    for name,yaw in DOCKS.items():
        path=frames[:,1:6].copy()
        path[:,0]-=yaw
        lift,forward=loaded_path(kin,yaw,path[537])
        assert guard.validate(seed,path[270:538],None)>.001
        assert guard.validate(path[537],lift,None)>.001
        assert guard.validate(lift[0],[*lift,forward],name)>.001
        seed=forward
        flat=name=='tool_flat'
        for slot in ([[.2,.1,.015],[.2,.1,.035]] if flat else [[.2,.18,.152]]):
            h=.118 if flat else .231
            pre=[.2,-.1,h]
            q=kin.align_flat(kin.solve(pre,seed,.00035),seed[4])
            assert guard.validate(seed,[q],name)>.001
            for dest in [[.2,-.1,.075 if flat else .212],pre,[*slot[:2],h],slot,[*slot[:2],h]]:
                start=kin.fk(q)[:3,3]
                n=max(3,int(np.ceil(np.linalg.norm(start-dest)/.006)))
                for xyz in np.linspace(start,dest,n+1)[1:]:
                    nxt=kin.align_flat(kin.solve(xyz,q,.00035),q[4])
                    assert guard.validate(q,[nxt],name)>.001
                    q=nxt
            seed=q
        if flat:
            down,front=loaded_path(kin,yaw,path[93])
            assert guard.validate(seed,[front,*down[::-1]],name)>.001
            assert guard.validate(down[0],path[93:271],None)>.001
            seed=path[270]


@pytest.mark.parametrize('name,yaw', DOCKS.items())
def test_loaded_dock_corridor(name,yaw):
    recorded=np.loadtxt(root/'config/swap.csv',delimiter=',')
    seat,rotation=parked(yaw)
    # Both halves must clear the top of the posts before turning.
    for t in (3.1,17.9):
        seed=recorded[np.argmin(abs(recorded[:,0]-t)),1:6].copy()
        seed[0]-=yaw
        lift,forward=loaded_path(kin,yaw,seed)
        assert np.allclose(forward[1:],lift[-1,1:])
        assert forward[0]==0.
        assert LIFT>.040+.039+.010
        for a,b in zip(lift,lift[1:]):
            for q in np.linspace(a,b,5):
                tform=kin.fk(q)
                face=(tform @ [0.,0.,-.0543,1.])[:3]
                assert np.linalg.norm(face[:2]-seat[:2])<.0001
                assert abs(tform[2,2])<.0001
        for q in np.linspace(lift[-1],forward,101):
            assert kin.fk(q)[2,3]-seat[2]>.095
    world=ET.parse(root/'worlds/pharma_cell.sdf')
    assert len(world.findall(f".//model[@name='{name}_dock']/link/collision"))>=2
