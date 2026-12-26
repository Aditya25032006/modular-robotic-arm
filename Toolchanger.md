# Tool changer

The workcell uses a common FR1 coupling and two R1 holders. The arm approaches the seated tool, locks it, lifts vertically by 105 mm and turns only after clearing the holder. Parking reverses the path. The Gazebo plugin brakes the released tool.

![Tool station](evidence/grippers/station.png)

The separate bench replays a recorded upstream MuJoCo tool exchange.

~~~bash
source ./env.sh
ros2 launch modular_arm_sim bench.launch.py
~~~

Stop the bench before starting the workcell. The tools share ROS and Gazebo names. The bench is a single-tool exchange replay. The workcell uses the simulated fixed joint and powered jaw slides.
