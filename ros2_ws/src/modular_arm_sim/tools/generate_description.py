from pathlib import Path
import xml.etree.ElementTree as E
import shutil
root=Path(__file__).resolve().parents[4]
pkg=Path(__file__).resolve().parents[1]
src=root/"upstream/SO-ARM100/Simulation/SO101"
robot=E.parse(src/"so101_new_calib.urdf").getroot()
robot.set("name","modular_so101")
for j in list(robot.findall("joint")):
    if j.get("name")=="gripper": robot.remove(j)
for link in list(robot.findall("link")):
    if link.get("name")=="moving_jaw_so101_v1_link": robot.remove(link)
    elif link.get("name")=="gripper_link":
        for tag in ("visual","collision"):
            for item in list(link.findall(tag)): link.remove(item)
            item=E.SubElement(link,tag)
            E.SubElement(item,"origin",xyz="0 0 -0.025",rpy="0 0 0")
            geom=E.SubElement(item,"geometry")
            E.SubElement(geom,"cylinder",radius="0.022",length="0.05")
            if tag=="visual":
                mat=E.SubElement(item,"material",name="wrist_grey")
                E.SubElement(mat,"color",rgba="0.25 0.28 0.32 1")
for mesh in robot.findall(".//mesh"):
    name=Path(mesh.get("filename")).name
    dest=pkg/"description/meshes"/name
    if not dest.exists(): shutil.copy2(src/"assets"/name,dest)
    mesh.set("filename","package://modular_arm_sim/meshes/"+name)
E.SubElement(robot,"link",name="world")
j=E.SubElement(robot,"joint",name="world_fixed",type="fixed")
E.SubElement(j,"parent",link="world")
E.SubElement(j,"child",link="base_link")
E.SubElement(j,"origin",xyz="0 0 0.13",rpy="0 0 0")
control=E.SubElement(robot,"ros2_control",name="GazeboSimSystem",type="system")
hardware=E.SubElement(control,"hardware")
E.SubElement(hardware,"plugin").text="gz_ros2_control/GazeboSimSystem"
for name in ["shoulder_pan","shoulder_lift","elbow_flex","wrist_flex","wrist_roll"]:
    j=E.SubElement(control,"joint",name=name)
    E.SubElement(j,"command_interface",name="position")
    E.SubElement(j,"state_interface",name="position")
    E.SubElement(j,"state_interface",name="velocity")
gaz=E.SubElement(robot,"gazebo")
plugin=E.SubElement(gaz,"plugin",filename="gz_ros2_control-system",name="gz_ros2_control::GazeboSimROS2ControlPlugin")
E.SubElement(plugin,"parameters").text="__CONTROLLERS_YAML__"
E.indent(robot)
E.ElementTree(robot).write(pkg/"description/so101_sim.urdf",encoding="utf-8",xml_declaration=True)
print("Generated",len(list((pkg/"description/meshes").glob("*"))),"meshes")
