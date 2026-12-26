"""Generate a provisional workcell. Run from the package root."""
from pathlib import Path
import sys
import xml.etree.ElementTree as E
import numpy as np
from scipy.spatial.transform import Rotation
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from modular_arm_sim.kinematics import ArmKinematics

world = E.Element('sdf', version='1.9')
w = E.SubElement(world, 'world', name='pharma_cell')
E.SubElement(w, 'gravity').text = '0 0 -9.81'
for lib, cls in [('libgz-sim8-physics-system.so', 'gz::sim::systems::Physics'),
                 ('libgz-sim8-user-commands-system.so', 'gz::sim::systems::UserCommands'),
                 ('libgz-sim8-scene-broadcaster-system.so', 'gz::sim::systems::SceneBroadcaster'),
                 ('libgz-sim8-sensors-system.so', 'gz::sim::systems::Sensors')]:
    p = E.SubElement(w, 'plugin', filename=lib, name=cls)
    if 'Sensors' in cls:
        E.SubElement(p, 'render_engine').text = 'ogre'
light = E.SubElement(w, 'light', name='sun', type='directional')
E.SubElement(light, 'pose').text = '0 0 3 0 0 0'
E.SubElement(light, 'diffuse').text = '0.9 0.9 0.9 1'
E.SubElement(light, 'specular').text = '0.2 0.2 0.2 1'
E.SubElement(light, 'direction').text = '-0.3 0.2 -1'


def model(name, pose):
    m = E.SubElement(w, 'model', name=name)
    E.SubElement(m, 'static').text = 'true'
    E.SubElement(m, 'pose').text = pose
    return E.SubElement(m, 'link', name='body')


def shape(link, name, kind, dimensions, pose, color, collision=True):
    for tag in (('visual', 'collision') if collision else ('visual',)):
        node = E.SubElement(link, tag, name=name + '_' + tag)
        E.SubElement(node, 'pose').text = pose
        geom = E.SubElement(node, 'geometry')
        g = E.SubElement(geom, kind)
        if kind == 'box':
            E.SubElement(g, 'size').text = dimensions
        else:
            radius, length = dimensions.split()
            E.SubElement(g, 'radius').text = radius
            E.SubElement(g, 'length').text = length
        if tag == 'visual':
            mat = E.SubElement(node, 'material')
            E.SubElement(mat, 'ambient').text = color
            E.SubElement(mat, 'diffuse').text = color


gray = '0.32 0.36 0.4 1'
dark = '0.12 0.15 0.18 1'
card = '0.63 0.42 0.23 1'
shape(model('floor', '0 0 -0.025 0 0 0'), 'floor', 'box', '2 2 0.05', '0 0 0 0 0 0', gray)
shape(model('arm_pedestal', '0 0 0.1025 0 0 0'), 'stand', 'cylinder', '0.046 0.205', '0 0 0 0 0 0', dark)
# IFRA frame local +Y becomes tabletop +X. The working surface stays at 65 mm.
import shutil
from modular_arm_sim.docking import DOCKS, station, parked
root=Path(__file__).resolve().parents[4]
ifra=root/'upstream/IFRA_ConveyorBelt'
shutil.copy(ifra/'LICENSE','description/IFRA_LICENSE')
shutil.copy(ifra/'conveyorbelt_gazebo/models/conveyor_belt/meshes/conveyor_belt.stl','description/meshes/ifra.stl')
belt = model('conveyor', '0.125 -0.10 0 0 0 0')
v=E.SubElement(belt,'visual',name='ifra_frame')
E.SubElement(v,'pose').text='0 0 0 0 0 -1.570796327'
mesh=E.SubElement(E.SubElement(v,'geometry'),'mesh')
E.SubElement(mesh,'uri').text='model://modular_arm_sim/meshes/ifra.stl'
E.SubElement(mesh,'scale').text='0.2 0.266666667 0.081'
shape(belt,'belt','box','0.32 0.085 0.004','0 0 0.063 0 0 0',dark)
for i,x in enumerate([-.144,.144]):
    shape(belt,'roller'+str(i),'cylinder','0.016 0.092',f'{x} 0 .047 1.5707963 0 0',gray)
for i,y in enumerate([-.043,.043]):
    shape(belt,'rail'+str(i),'box','0.32 0.003 0.012',f'0 {y} .062 0 0 0',gray)
motor=model('NEMA17','0.269 -0.176 0.047 0 0 0')
shape(motor,'case','box','.0423 .040 .0423','0 0 0 0 0 0',dark)
for i,y in enumerate([-.018,.018]):
    shape(motor,'cap'+str(i),'box','.0423 .004 .0423',f'0 {y} 0 0 0 0',gray,False)
shaft=model('drive_shaft','0.269 -0.151 0.047 0 0 0')
shape(shaft,'coupling','cylinder','.007 .010','0 0 0 1.5707963 0 0','0.9 0.72 0.18 1',False)
shape(shaft,'index','box','.002 .009 .002','0 0 .007 0 0 0',dark,False)
box = model('packing_box', '0.20 0.14 0 0 0 0')
shape(box, 'floor', 'box', '0.164 0.174 0.002', '0 0 0.001 0 0 0', card)
for i, x in enumerate((-0.081, 0.081)):
    shape(box, 'end' + str(i), 'box', '0.002 0.17 0.038', f'{x} 0 0.021 0 0 0', card)
for i, y in enumerate((-0.086, 0.086)):
    shape(box, 'side' + str(i), 'box', '0.164 0.002 0.038', f'0 {y} 0.021 0 0 0', card)
shape(model('block_1', '0.20 -0.10 0.075 0 0 0'), 'package', 'box', '0.10 0.05 0.02', '0 0 0 0 0 0', '0.9 0.12 0.04 1')
shape(model('block_2', '0.075 -0.10 0.075 0 0 0'), 'package', 'box', '0.10 0.05 0.02', '0 0 0 0 0 0', '0.9 0.12 0.04 1')
shape(model('cylinder_1', '-0.005 -0.10 0.14 0 0 0'), 'package', 'cylinder', '0.025 0.15', '0 0 0 0 0 0', '0.03 0.25 0.95 1')
from copy import deepcopy
bench=E.parse('worlds/bench.sdf')
arm=E.parse('description/so101_sim.urdf')
wrist=arm.find("link[@name='gripper_link']")
wrist.remove(wrist.find('visual'))
for v in E.parse('description/bench.urdf').findall("link[@name='gripper_link']/visual"):
    wrist.append(v)
arm.find("joint[@name='gripper_frame_joint']/origin").set('xyz','0 0 -0.125')
arm.find("joint[@name='world_fixed']/origin").set('xyz','0 0 .205')
arm.write('description/desktop.urdf')
def pose_string(p,r):
    return ' '.join(map(str,np.r_[p,r.as_euler('xyz')]))
for name,yaw in DOCKS.items():
    dock=deepcopy(bench.find(".//model[@name='dock_R1']"))
    dock.set('name',name+'_dock')
    dock.find('pose').text=pose_string(*station(yaw,[.281,0,.305],Rotation.from_euler('z',.000756)))
    # Separate solid cheeks leave the real R1 slot open in DART.
    for side in (-1,1):
        cheek=E.SubElement(dock.find('link'),'collision',name=f'cheek_{side}')
        E.SubElement(cheek,'pose').text=f'.006 {side*.051} 0 0 0 0'
        E.SubElement(E.SubElement(E.SubElement(cheek,'geometry'),'box'),'size').text='.012 .020 .080'
    w.append(dock)
    p,_=station(yaw,[.306,0,.1025],Rotation.identity())
    shape(model(name+'_riser',f'{p[0]} {p[1]} .1025 0 0 {yaw}'),'base','box','.12 .16 .205','0 0 0 0 0 0',gray)
    tool=model(name,pose_string(*parked(yaw)))
    for v in bench.findall(".//model[@name='FR1']/link/visual"):
        if v.get('name') in ['plate','pins','rotor','shaft','body','pinion']:
            tool.append(deepcopy(v))
    from jaws import build
    build(tool,w.find(f"model[@name='{name}']"),shape,name=='tool_round')
cam = model('overhead_camera', '0.20 0 1.0 0 1.57079632679 0')
sensor = E.SubElement(cam, 'sensor', name='rgbd', type='rgbd_camera')
E.SubElement(sensor, 'always_on').text = 'true'
E.SubElement(sensor, 'update_rate').text = '5'
E.SubElement(sensor, 'topic').text = '/overhead'
camera = E.SubElement(sensor, 'camera')
E.SubElement(camera, 'horizontal_fov').text = '1.05'
image = E.SubElement(camera, 'image')
for k, v in [('width', '640'), ('height', '480'), ('format', 'R8G8B8')]:
    E.SubElement(image, k).text = v
clip = E.SubElement(camera, 'clip')
E.SubElement(clip, 'near').text = '0.05'
E.SubElement(clip, 'far').text = '2.0'
web = model('overview_camera', '0.55 -0.55 0.55 0 0.7 2.35')
s = E.SubElement(web, 'sensor', name='webcam', type='camera')
E.SubElement(s, 'topic').text = '/overview'
E.SubElement(s, 'always_on').text = 'true'
E.SubElement(s, 'update_rate').text = '2'
c = E.SubElement(s, 'camera')
E.SubElement(c, 'horizontal_fov').text = '1.05'
im = E.SubElement(c, 'image')
for k, v in [('width', '640'), ('height', '480'), ('format', 'R8G8B8')]:
    E.SubElement(im, k).text = v
cl = E.SubElement(c, 'clip')
E.SubElement(cl, 'near').text = '0.05'
E.SubElement(cl, 'far').text = '3'
from desktop_details import install
install(w,shape)
# Low-rate inspection views. The two jaw cameras follow the tool bodies.
def inspection(link,key,pose,fov):
    camera=deepcopy(s)
    camera.set('name',key)
    camera.find('topic').text='/inspection/'+key
    camera.find('always_on').text='false'
    E.SubElement(camera,'pose').text=pose
    camera.find('camera/horizontal_fov').text=str(fov)
    camera.find('camera/image/width').text='960'
    camera.find('camera/image/height').text='720'
    camera.find('camera/clip/near').text='.008'
    link.append(camera)

for name in DOCKS:
    inspection(w.find(f"model[@name='{name}']/link"),name,
               '.046 -.164 -.015 0 .285 1.844',.88)
inspection(model('station_view','.246 -.486 .456 0 0 0'),'station','0 0 0 0 .49 2.38',.85)
inspection(model('cell_view','.79 -.484 .63 0 0 0'),'workspace','0 0 0 0 .49 2.55',.97)
E.indent(world)
E.ElementTree(world).write('worlds/pharma_cell.sdf', encoding='utf-8', xml_declaration=True)
