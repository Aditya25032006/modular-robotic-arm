# Modular Robotic Arm

A ROS 2 Jazzy and Gazebo Harmonic simulation of a desktop SO-101 arm that transfers sealed pharmaceutical packages from an indexed conveyor to a receiving tray. It stacks two cartons and places an upright cylindrical bottle using an automatic tool change.

![Gazebo workcell](evidence/grippers/packed.png)

[Download the 10-image development gallery](evidence/gripper-images.zip) · [Gallery HTML](evidence/gripper-gallery.html)

## What is included

- ROS 2 package with arm control, RGB-D detection, conveyor indexing and pick-and-place sequencing
- Gazebo world with two tool stations, a conveyor, a tray and packages
- Carton jaws and four-post bottle gripper with opposed rack slides and a pinion
- DART plugin for tool exchange, position-driven jaws and simulated package attachment
- SolidCraft, STEP and STL concept CAD in [cad](cad)
- [Verification report](evidence/verification.md) and [joint and sequence log](evidence/grippers/sequence.txt)

The carton measures 100 × 50 × 20 mm. The bottle is 50 mm in diameter and 150 mm tall. Both are simulated at 200 g. The tray layout is provisional.

### Development views

| Carton rack and pinion | Tool-changing station |
| --- | --- |
| ![Carton drive](evidence/grippers/flat-drive.png) | ![Tool station](evidence/grippers/station.png) |

![Conveyor detail](evidence/conveyor-detail.png)

## Run on Ubuntu 24.04

Install ROS 2 Jazzy using the [official installation guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html). Gazebo Harmonic is supplied through the ROS Gazebo packages. From a terminal in this repository, run

~~~bash
sudo apt update
sudo apt install ros-jazzy-ros-base ros-jazzy-ros-gz-sim \
  ros-jazzy-ros-gz-bridge ros-jazzy-gz-ros2-control \
  ros-jazzy-joint-trajectory-controller ros-jazzy-joint-state-broadcaster \
  ros-jazzy-robot-state-publisher python3-colcon-common-extensions \
  python3-rosdep python3-numpy python3-scipy python3-pytest \
  build-essential libeigen3-dev libprotobuf-dev
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths ros2_ws/src --ignore-src -r -y
./scripts/build_lock.sh
cd ros2_ws
colcon build --symlink-install
cd ..
source ./env.sh
ros2 launch modular_arm_sim workcell.launch.py
~~~

Run from the repository root. Gazebo opens and the demonstration runs automatically. Stop with Ctrl+C. For a stationary scene use `demo:=false`. For a server-only run use `gui:=false` with a working rendering environment for the cameras.

## How the grippers work

The 16-tooth pinion turns 0.5 radians to move each rack 5 mm. The carton contact faces close from 60 mm to 50 mm. Each bottle rack carries a crosshead with two sleeved posts, giving four supported contact points. The controller checks the simulated joint positions before attaching a package.

![Bottle grasp](evidence/grippers/bottle-held.png)

The simulation uses position-driven slides and an ideal fixed joint for the payload. Friction, slip, motor torque and latch strength remain unverified. The conveyor is indexed kinematically. The clearance check samples arm and tool bounds against the tray and excludes the payload and other obstacles.

## Tests and inspection

~~~bash
source ./env.sh
cd ros2_ws/src/modular_arm_sim
python3 -m pytest -q test
~~~

The optional mesh sweep test uses `python-fcl`. Install it in a Python environment compatible with ROS and run the tests with that environment active. The recorded run passed 30 tests including the mesh sweep. The suite skips that test when python-fcl is absent.

For joint readings during a run, inspect the Gazebo terminal output for CellLock messages. Camera views are available on `/inspection/tool_flat`, `/inspection/tool_round`, `/inspection/station` and `/inspection/workspace`.

## Codex setup

Open this repository as a Codex project. Install or enable the GitHub plugin if you want Codex to work with GitHub. Connect your own account and grant access to the repository. Local simulation needs ROS and Gazebo as described above. SolidCraft is optional for editing the native CAD files.

The project used the skill finder, ROS 2, robot perception and robotics testing workflows. Robot bringup was reviewed for future hardware work. Graphify was used for scoped code navigation in the development vault. Codex skills can be installed from a repository or placed in `.agents/skills/<name>/SKILL.md`. Review third-party skill instructions before installing them.

~~~bash
npx skills add https://github.com/arpitg1304/robotics-agent-skills --skill ros2
npx skills add https://github.com/arpitg1304/robotics-agent-skills --skill robot-perception
npx skills add https://github.com/arpitg1304/robotics-agent-skills --skill robotics-testing
~~~

These commands install optional agent guidance. Codex can select skills automatically or through `/skills`. MCP connections are configured separately in Codex settings. See the [skills guide](https://developers.openai.com/codex/skills/) and [MCP guide](https://developers.openai.com/codex/mcp/). The local Graphify vault and private session history are excluded.

## Development tools and commands

The work used Git, Python, ROS 2, colcon, Gazebo, SolidCraft, pytest and python-fcl. The upstream CAD scripts use build123d. The historical MuJoCo bench uses the upstream toolchanger simulator and its Python dependencies.

~~~bash
# Regenerate the world from the packaged assets
cd ros2_ws/src/modular_arm_sim
python3 tools/generate_world.py
cd ../../..

# Rebuild the plugin and ROS package
./scripts/build_lock.sh
source ./env.sh
(cd ros2_ws && colcon build --symlink-install)
~~~

The checked-in meshes and world are ready to use. The optional scripts for regenerating the arm and bench refer to pinned source snapshots in `upstream/`. CAD files are conceptual and require engineering review before fabrication.

## Credits and licenses

- [SO-ARM100 by TheRobotStudio and contributors](https://github.com/TheRobotStudio/SO-ARM100), via [chaseab's fork](https://github.com/chaseab/SO-ARM100), supplies the arm description and meshes. Apache-2.0.
- [SO-101 tool changer by Chase Bonfiglio / Logic Frame Co](https://github.com/chaseab/so101-toolchanger) supplies the coupling, dock and FR1 geometry. Hardware uses CERN-OHL-W-2.0 and code uses GPL-3.0-or-later. The jaw carriers and simulation integration were modified for this project.
- [IFRA ConveyorBelt by IFRA Group, Cranfield University](https://github.com/IFRA-Cranfield/IFRA_ConveyorBelt) supplies the conveyor frame mesh. Apache-2.0.
- [Gazebo Conveyor by rokokoo](https://github.com/rokokoo/gazebo-conveyor) was evaluated as a reference. Its GPL-3.0 license is retained in `upstream/gazebo-conveyor-LICENSE`. Its code is not included.

Upstream snapshots and notices are in `upstream/` and `ros2_ws/src/modular_arm_sim/description/`. Source revisions are listed in [upstream/REVISIONS.md](upstream/REVISIONS.md). Each upstream component retains its license. This project is unaffiliated with the upstream authors.
