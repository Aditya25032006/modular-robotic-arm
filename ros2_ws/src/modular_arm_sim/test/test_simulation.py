from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import pytest

from modular_arm_sim.conveyor import ConveyorPID
from modular_arm_sim.kinematics import ArmKinematics

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def arm():
    return ArmKinematics(ROOT / 'description/so101_sim.urdf')


@pytest.mark.parametrize('point', [
    [0.15, -0.06, 0.20], [0.15, 0.06, 0.20],
    [0.20, -0.10, 0.075], [0.20, -0.10, 0.185],
    [0.20, 0.10, 0.012], [0.20, 0.16, 0.122],
])
def test_downward_poses(arm, point):
    q = arm.solve(point, np.zeros(5))
    pose = arm.fk(q)
    assert np.linalg.norm(pose[:3, 3] - point) < 0.003
    assert np.linalg.norm(pose[:3, 2] - [0, 0, -1]) < 0.03
    assert np.all(q >= arm.lower) and np.all(q <= arm.upper)


def test_unreachable_pose(arm):
    with pytest.raises(ValueError):
        arm.solve([2, 2, 2], np.zeros(5))


def test_conveyor_stops_and_respects_speed_limit():
    pid = ConveyorPID()
    position = 0.07
    for _ in range(1000):
        velocity = pid.update(0.20 - position, 0.1)
        assert abs(velocity) <= pid.speed_limit
        position += velocity * 0.1
    assert abs(position - 0.20) < 0.001
    with pytest.raises(ValueError):
        pid.update(1, 0)


def test_world_has_required_models():
    world = ET.parse(ROOT / 'worlds/pharma_cell.sdf').find('world')
    names = {m.get('name') for m in world.findall('model')}
    assert {'conveyor', 'packing_box', 'block_1', 'cylinder_1',
            'tool_flat', 'tool_round', 'overhead_camera'} <= names
    assert world.find(".//sensor[@type='rgbd_camera']") is not None


def test_description_meshes_exist():
    root = ET.parse(ROOT / 'description/so101_sim.urdf')
    for mesh in root.findall('.//mesh'):
        assert (ROOT / 'description/meshes' / Path(mesh.get('filename')).name).is_file()
