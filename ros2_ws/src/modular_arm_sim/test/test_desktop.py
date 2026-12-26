from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import pytest
from modular_arm_sim.conveyor import StepDrive, ConveyorPID
from modular_arm_sim.docking import DOCKS, parked
from modular_arm_sim.kinematics import ArmKinematics

ROOT = Path(__file__).resolve().parents[1]
arm = ArmKinematics(ROOT/'description/desktop.urdf')
frames = np.loadtxt(ROOT/'config/swap.csv',delimiter=',')

@pytest.mark.parametrize('yaw', DOCKS.values())
def test_dock(yaw):
    path=frames[:,1:6].copy()
    path[:,0]-=yaw
    assert (path>=arm.lower).all() and (path<=arm.upper).all()
    for t in [3.1,17.9]:
        q=path[np.argmin(abs(frames[:,0]-t))]
        face=arm.fk(q)@np.array([0,0,-.0543,1])
        assert np.linalg.norm(face[:3]-parked(yaw)[0])<.001
    assert np.ptp(path[:,4])>np.pi/4

@pytest.mark.parametrize('power',[0,25,50,100])
def test_step_drive(power):
    d=StepDrive(.055)
    distance=d.advance(power,1,.2)
    assert abs(distance-.055*power/100)<d.pitch
    assert distance==d.count*d.pitch
    with pytest.raises(ValueError):d.advance(101,.1,.1)

def test_two_feeds():
    d=StepDrive(.055)
    for target in [.125,.205]:
        pid=ConveyorPID()
        for _ in range(250):
            error=target-d.count*d.pitch
            if error<=d.pitch/2:break
            d.advance(100*pid.update(error,.1)/.055,.1,error)
        assert abs(target-d.count*d.pitch)<=d.pitch/2

def test_desktop_sequence():
    for tool,yaw in DOCKS.items():
        flat=tool=='tool_flat'
        q=frames[-1,1:6].copy()
        q[0]-=yaw
        for z in ([.012,.032] if flat else [.149]):
            h=.075 if flat else .212
            y=.1 if flat else .16
            clearance=.202 if flat else .339
            for point,transit in [([.2,-.1,h+.035],True),([.2,-.1,h],False),
                                  ([.2,-.1,clearance],True),([.2,y,clearance],True),
                                  ([.2,y,z],False)]:
                seed=q.copy()
                q=(arm.solve_transit if transit else arm.solve)(point,seed)
                if flat:
                    q=arm.align_flat(q,seed[4])
                    if not transit:assert abs(arm.fk(q)[1,0])>.999
                assert np.linalg.norm(arm.fk(q)[:3,3]-point)<.006

def test_bench_parts():
    root=ET.parse(ROOT/'worlds/bench.sdf')
    meshes=root.findall('.//mesh')
    assert len(meshes)==19
    assert all((ROOT/'description/meshes'/Path(m.findtext('uri')).name).exists() for m in meshes)
    assert len(ET.parse(ROOT/'description/bench.urdf').findall("link[@name='gripper_link']/visual"))==11
