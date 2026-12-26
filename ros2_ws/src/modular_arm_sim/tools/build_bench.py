"""Assemble the upstream master, FR1 and R1 dock without remeshing."""
from pathlib import Path
import shutil
import xml.etree.ElementTree as E
import numpy as np
pkg=Path(__file__).resolve().parents[1]
root=pkg.parents[2]
tc=root/'upstream/so101-toolchanger'
frames=np.loadtxt(root/'evidence/poses.csv',delimiter=',')
np.savetxt(pkg/'config/swap.csv',frames,delimiter=',',fmt='%.10g')
arm=E.parse(pkg/'description/so101_sim.urdf')
arm.find(".//joint[@name='world_fixed']/origin").set('xyz','0 0 0')
for joint,q in zip(arm.findall('ros2_control/joint'),frames[0,1:6]):
    E.SubElement(joint.find('state_interface'),'param',name='initial_value').text=str(q)
wrist=arm.find("link[@name='gripper_link']")
wrist.remove(wrist.find('visual'))
world=E.parse(pkg/'worlds/pharma_cell.sdf')
w=world.find('world')
for m in w.findall('model'):
    if m.get('name')!='floor':w.remove(m)
def model(name,pose):
    m=E.SubElement(w,'model',name=name)
    E.SubElement(m,'static').text='true'
    E.SubElement(m,'pose').text=pose
    return E.SubElement(m,'link',name='body')
dock=model('dock_R1','0.281 0 0.1 0 0 0.000756')
tool=model('FR1','0.274 0 0.135 0 -1.570796327 0.000756')
for group,link,parts,color in [
 ('master_v4',wrist,'master_hub_v4 master_cage_v4 master_strap_v4 master_carrier_v4 master_ring_v4q master_plunger0_v4b master_plunger1_v4b master_plunger2_v4b master_backpad_TPU_v4 master_farpad_TPU_v4 master_dowels_v4','0.07 0.44 0.68 1'),
 ('master_v4',dock,'db_frame db_bar_front db_bar_back','0.18 0.24 0.30 1'),
 ('dock_v5',dock,'dock_post_asbuilt cradle_col_L cradle_col_R stop_pad_L stop_pad_R','0.31 0.43 0.49 1'),
 ('tool_fr1',tool,'body cover pinion shaft rotor plate pins jaw1 jaw2 finray1 finray2','0.95 0.48 0.085 1')]:
    for part in parts.split():
        f=tc/'stl'/group/(part+'.stl')
        dest=pkg/'description/meshes'/('tc_'+f.name)
        shutil.copyfile(f,dest)
        col='0.12 0.17 0.20 1' if part.startswith(('finray','master_dowels','pins','master_carrier','jaw')) else color
        v=E.SubElement(link,'visual',name=part)
        mesh=E.SubElement(E.SubElement(v,'geometry'),'mesh')
        mat=E.SubElement(v,'material',name=part)
        if link is wrist:
            E.SubElement(v,'origin',xyz='0.0005 0 -0.0085',rpy='0 0 0')
            mesh.attrib.update(filename='package://modular_arm_sim/meshes/'+dest.name,scale='0.001 0.001 0.001')
            E.SubElement(mat,'color',rgba=col)
        else:
            E.SubElement(mesh,'uri').text='model://modular_arm_sim/meshes/'+dest.name
            E.SubElement(mesh,'scale').text='0.001 0.001 0.001'
            for tag in ['ambient','diffuse']:E.SubElement(mat,tag).text=col
for tree,file in [(arm,'description/bench.urdf'),(world,'worlds/bench.sdf')]:
    E.indent(tree);tree.write(pkg/file)
for f in [tc/'NOTICE',tc/'LICENSES/CERN-OHL-W-2.0.txt']:
    shutil.copy(f,pkg/'description'/('TC_'+f.name))
cfg=(pkg/'config/gui.config').read_text().replace('0.85 -0.85 0.75 0 0.55 2.25','0.38 -0.208 0.205 0 0.39 1.985')
(pkg/'config/bench.config').write_text(cfg)
