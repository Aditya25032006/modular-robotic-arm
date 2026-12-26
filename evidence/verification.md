# Simulation verification

The recorded Gazebo workcell completed two carton placements, an automatic tool exchange and upright bottle placement.

- [30 passing tests](grippers/tests.txt)
- [Joint and sequence log](grippers/sequence.txt)
- [Final package poses](grippers/poses.txt)
- [Development images](gripper-gallery.html)
- [Earlier docking mesh replay](grippers/dock-recheck.txt)

Both rack slides reached 5 mm and the pinion reached 0.5 rad. The maximum final package centre error in the recorded run was approximately 0.116 mm. The minimum sampled tray clearance was 2.76 mm. The docking mesh replay used an earlier station trace with the updated meshes, so it does not establish continuous clearance for the new motion.

The simulation uses a fixed joint to retain the package. Jaw force, friction, slip, latch strength and motor torque require further validation.
