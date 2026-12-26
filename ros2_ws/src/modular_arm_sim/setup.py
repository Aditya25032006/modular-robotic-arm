from pathlib import Path
from setuptools import setup

name = 'modular_arm_sim'
resources = []
for directory in ('launch', 'config', 'worlds', 'description', 'description/meshes'):
    files = [str(p) for p in Path(directory).glob('*') if p.is_file()]
    destination = 'meshes' if directory == 'description/meshes' else directory
    resources.append(('share/' + name + '/' + destination, files))
setup(name=name, version='0.1.0', packages=[name],
      data_files=[('share/ament_index/resource_index/packages', ['resource/' + name]),
                  ('share/' + name, ['package.xml'])] + resources,
      install_requires=['setuptools'], zip_safe=False,
      maintainer='Modular Robotic Arm project', maintainer_email='maintainer@example.com',
      description='SO-101 pick-and-place simulation', license='Apache-2.0 AND CERN-OHL-W-2.0 AND GPL-3.0-or-later',
      entry_points={'console_scripts': [
          'swap_replay = modular_arm_sim.replay:main',
          'package_detector = modular_arm_sim.perception:main',
          'pick_place = modular_arm_sim.sequence:main']})
