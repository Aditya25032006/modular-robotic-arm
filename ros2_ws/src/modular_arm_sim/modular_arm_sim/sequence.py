"""DART fixed-joint pickup with a kinematically indexed conveyor."""
import threading
import time

import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Int64
from trajectory_msgs.msg import JointTrajectoryPoint

from .conveyor import ConveyorPID, StepDrive
from .docking import DOCKS, loaded_path, parked, LIFT
from .clearance import TrayGuard
from std_msgs.msg import Float64
from rclpy.duration import Duration
from .kinematics import ArmKinematics, JOINTS


def fill_pose(msg, xyz, quaternion):
    msg.position.x, msg.position.y, msg.position.z = map(float, xyz)
    msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = map(float, quaternion)


def xyz_of(pose):
    return np.array([pose.position.x, pose.position.y, pose.position.z])


def matrix_pose(t):
    return t[:3, 3], Rotation.from_matrix(t[:3, :3]).as_quat()


class PickPlace(Node):
    def __init__(self):
        super().__init__('pick_place')
        self.declare_parameter('urdf_path', '')
        self.kin = ArmKinematics(self.get_parameter('urdf_path').value)
        self.declare_parameter('block_slots', [0.20, 0.10, 0.012, 0.20, 0.10, 0.032])
        self.declare_parameter('cylinder_slot', [0.20, 0.16, 0.077])
        for name, default in [('conveyor_kp', 1.8), ('conveyor_ki', 0.15),
                              ('conveyor_kd', 0.02), ('conveyor_speed_limit', 0.055)]:
            self.declare_parameter(name, default)
        slots = self.get_parameter('block_slots').value
        if len(slots) != 6:
            raise ValueError('block_slots must contain two XYZ positions')
        self.block_slots = [slots[:3], slots[3:]]
        self.cylinder_slot = self.get_parameter('cylinder_slot').value
        if len(self.cylinder_slot) != 3:
            raise ValueError('cylinder_slot must contain one XYZ position')
        self.drive = StepDrive(self.get_parameter('conveyor_speed_limit').value)
        self.power = self.create_publisher(Float64, '/conveyor/power_percent', 10)
        self.steps = self.create_publisher(Int64, '/conveyor/microsteps', 10)
        self.lock = threading.Lock()
        self.joints = None
        self.detections = {}
        self.active_tool = None
        self.guard=TrayGuard(self.get_parameter('urdf_path').value,self.kin)
        self.min_gap=float('inf')
        self.stop_event = threading.Event()
        self.create_subscription(JointState, '/joint_states', self.on_joints, 20)
        for kind in ('block', 'cylinder'):
            self.create_subscription(PoseStamped, '/detections/' + kind,
                                     lambda msg, k=kind: self.on_detection(k, msg), 10)
        self.encoder = self.create_publisher(Int64, '/conveyor/encoder_ticks', 10)
        self.stopped = self.create_publisher(Bool, '/conveyor/stopped', 10)
        self.status = self.create_publisher(Bool, '/pick_place/complete', 10)
        self.pose_client = self.create_client(SetEntityPose, '/world/pharma_cell/set_pose')
        self.trajectory = ActionClient(self, FollowJointTrajectory,
                                       '/arm_trajectory_controller/follow_joint_trajectory')
        self.worker = threading.Thread(target=self.run, daemon=True)
        self.worker.start()

    def on_joints(self, msg):
        positions = dict(zip(msg.name, msg.position))
        if all(n in positions for n in JOINTS):
            with self.lock:
                self.joints = np.array([positions[n] for n in JOINTS])

    def on_detection(self, kind, msg):
        with self.lock:
            self.detections[kind] = (time.monotonic(), xyz_of(msg.pose))

    def request_pose(self, name, xyz, quat):
        req = SetEntityPose.Request()
        req.entity.name = name
        req.entity.type = Entity.MODEL
        fill_pose(req.pose, xyz, quat)
        return self.pose_client.call_async(req)

    def wait_future(self, future, timeout=60):
        until = time.monotonic() + timeout
        while rclpy.ok() and not self.stop_event.is_set() and time.monotonic() < until:
            if future.done():
                return future.result()
            time.sleep(0.02)
        raise TimeoutError('ROS operation timed out')

    def set_pose(self, name, xyz, quat=(0, 0, 0, 1)):
        response = self.wait_future(self.request_pose(name, xyz, quat), 15)
        if not response or not response.success:
            raise RuntimeError('Set pose rejected for ' + name)

    def move(self, target, transit=False):
        with self.lock:
            seed = None if self.joints is None else self.joints.copy()
        if seed is None:
            raise RuntimeError('Joint states unavailable')
        q = self.kin.solve_transit(target, seed) if transit else self.kin.solve(target, seed, tolerance=.00035)
        if self.active_tool:
            q = self.kin.align_flat(q,seed[4])
        self.move_joints(q)

    def move_joints(self, q):
        with self.lock:
            seed = self.joints.copy()
        self.min_gap=min(self.min_gap,self.guard.validate(seed,[q],self.active_tool))
        duration = max(2.0, float(np.max(np.abs(q - seed))) / 0.55)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(JOINTS)
        point = JointTrajectoryPoint()
        point.positions = q.tolist()
        point.velocities = [0.0] * len(JOINTS)
        point.time_from_start.sec = int(duration)
        point.time_from_start.nanosec = int((duration % 1) * 1e9)
        goal.trajectory.points = [point]
        handle = self.wait_future(self.trajectory.send_goal_async(goal))
        if not handle.accepted:
            raise RuntimeError('Trajectory rejected')
        result = self.wait_future(handle.get_result_async(), max(120, duration * 8))
        if result.result.error_code != 0:
            raise RuntimeError('Trajectory failed: ' + result.result.error_string)

    def command(self, value):
        import subprocess
        response = subprocess.run(['gz','service','-s','/cell/lock',
            '--reqtype','gz.msgs.StringMsg','--reptype','gz.msgs.Boolean',
            '--timeout','5000','--req',f'data: "{value}"'],
            capture_output=True,text=True,timeout=12)
        if 'data: true' not in response.stdout:
            raise RuntimeError(f'Joint operation {value} rejected: {response.stdout} {response.stderr}')

    def path(self, points, times):
        self.min_gap=min(self.min_gap,self.guard.validate(self.joints.copy(),points,self.active_tool))
        goal=FollowJointTrajectory.Goal()
        goal.trajectory.joint_names=list(JOINTS)
        for q,t in zip(points,times):
            pt=JointTrajectoryPoint(positions=q.tolist(),time_from_start=Duration(seconds=float(t)).to_msg())
            goal.trajectory.points.append(pt)
        handle=self.wait_future(self.trajectory.send_goal_async(goal))
        if not handle.accepted or self.wait_future(handle.get_result_async(),120).result.error_code:
            raise RuntimeError('Trajectory failed')

    def check_dock_position(self,yaw,dz):
        goal=parked(yaw)[0]+[0.,0.,dz]
        deadline=time.monotonic()+3.
        while time.monotonic()<deadline:
            with self.lock:
                face=self.kin.fk(self.joints)@np.array([0.,0.,-.0543,1.])
            if np.linalg.norm(face[:3]-goal)<.0005:
                self.get_logger().info(f'Dock height verified at {dz*1000:.0f} mm above seat')
                return
            time.sleep(.02)
        raise RuntimeError('Dock pose not reached, stopping exchange')

    def exchange(self, tool, yaw, returning=False):
        from pathlib import Path
        frames=np.loadtxt(Path(self.get_parameter('urdf_path').value).parents[1]/'config/swap.csv',delimiter=',')
        mid=np.argmin(abs(frames[:,0]-9))
        path=frames[:mid+1] if returning else frames[mid:]
        qs=path[:,1:6].copy()
        qs[:,0]-=yaw
        if np.any(qs<self.kin.lower) or np.any(qs>self.kin.upper):
            raise ValueError('Dock path exceeds joint limits')
        stop=np.argmin(abs(path[:,0]-(3.1 if returning else 17.9)))
        lift,forward=loaded_path(self.kin,yaw,qs[stop])
        times=.10*np.arange(1,len(lift)+1)
        if returning:
            self.move_joints(forward)
            self.move_joints(lift[-1])
            self.path(lift[::-1],times)
        else:
            self.move_joints(qs[0])
            self.path(qs[:stop+1],path[:stop+1,0]-path[0,0]+.1)
            self.move_joints(lift[0])
        # Let controller velocity decay before closing or releasing the lock.
        self.get_clock().sleep_for(Duration(seconds=.5))
        self.check_dock_position(yaw,0.)
        self.command('park' if returning else tool)
        self.active_tool=None if returning else tool
        if returning:
            self.path(qs[stop:],path[stop:,0]-path[stop,0]+.35)
        else:
            self.path(lift,times)
            self.check_dock_position(yaw,LIFT)
            self.move_joints(forward)
        self.get_logger().info(('Parked ' if returning else 'Fixed wrist joint: ')+tool)

    def detection(self, kind, after=0):
        until = time.monotonic() + 30
        while time.monotonic() < until and rclpy.ok():
            with self.lock:
                det = self.detections.get(kind)
            if det and det[0] > after and time.monotonic() - det[0] < 0.8:
                return det[1].copy()
            time.sleep(0.05)
        raise TimeoutError('No fresh ' + kind + ' detection in pick zone')

    def straight(self, target):
        seed=self.joints.copy()
        start=self.kin.fk(seed)[:3,3]
        n=max(3,int(np.ceil(np.linalg.norm(start-target)/.006)))
        points=[]
        for xyz in np.linspace(start,target,n+1)[1:]:
            q=self.kin.solve(xyz,seed,tolerance=.00035)
            q=self.kin.align_flat(q,seed[4])
            points.append(q)
            seed=q
        self.path(points,np.arange(1,n+1)*.085)

    def pick_and_place(self, kind, obj, tool, slot, after=0):
        if self.active_tool!=tool:raise RuntimeError('Wrong attachment')
        center=self.detection(kind,after)
        lift=.072 if kind=='cylinder' else 0.
        # Encoder-indexed belt with centred guides. Vision must confirm the stop.
        stop=np.array([.20,-.10,.14 if lift else .075])
        if np.linalg.norm(center-stop)>.009:
            raise RuntimeError(f'Vision disagrees with indexed stop: {center}')
        grip=stop+[0,0,lift]
        carry=.231 if lift else .118
        self.move([*grip[:2],carry])
        self.straight(grip)
        self.command('close')
        self.get_clock().sleep_for(Duration(seconds=.75))
        self.command(obj)
        self.get_logger().info('Fixed grasp: '+obj)
        self.straight([*grip[:2],carry])
        self.straight([*slot[:2],carry])
        self.straight([*slot[:2],slot[2]+lift+.003])
        self.command('release')
        self.command('open')
        self.get_clock().sleep_for(Duration(seconds=.75))
        self.straight([*slot[:2],carry])
        self.get_logger().info('Released and cleared: '+obj)

    def feed_object(self, name, start, z):
        params = [self.get_parameter('conveyor_' + key).value
                  for key in ('kp', 'ki', 'kd', 'speed_limit')]
        pid = ConveyorPID(*params)
        x, target, dt = start, 0.20, 0.1
        self.stopped.publish(Bool(data=False))
        for _ in range(250):
            if self.stop_event.is_set() or not rclpy.ok():
                return
            if target-x <= self.drive.pitch/2:
                break
            speed = max(0.,pid.update(target-x, dt))
            power = min(100.,100*speed/self.drive.limit)
            self.power.publish(Float64(data=power))
            x += self.drive.advance(power,dt,target-x)
            self.set_pose(name,[x,-.10,z])
            if name=='block_2':
                self.next_x = -.005+x-start
                self.set_pose('cylinder_1',[self.next_x,-.10,.14])
            travel = self.drive.count*self.drive.pitch
            self.set_pose('drive_shaft',[.269,-.151,.047],
                          Rotation.from_euler('y',travel/self.drive.radius).as_quat())
            self.encoder.publish(Int64(data=round(travel*1000)))
            self.steps.publish(Int64(data=self.drive.count))
            self.get_clock().sleep_for(Duration(seconds=dt))
        else:
            raise TimeoutError('Belt failed to settle')
        self.power.publish(Float64(data=0.0))
        self.stopped.publish(Bool(data=True))
        return time.monotonic()

    def run(self):
        try:
            self.status.publish(Bool(data=False))
            if not self.pose_client.wait_for_service(timeout_sec=120):
                raise TimeoutError('Gazebo pose service unavailable')
            if not self.trajectory.wait_for_server(timeout_sec=120):
                raise TimeoutError('Trajectory controller unavailable')
            end = time.monotonic() + 60
            while self.joints is None and time.monotonic() < end:
                time.sleep(0.05)
            if self.joints is None:
                raise TimeoutError('Joint states unavailable')
            self.stopped.publish(Bool(data=True))
            self.encoder.publish(Int64(data=0))
            self.detection('block')
            self.exchange('tool_flat', DOCKS['tool_flat'])
            self.pick_and_place('block', 'block_1', 'tool_flat', self.block_slots[0])
            stopped_at = self.feed_object('block_2', 0.075, 0.075)
            self.pick_and_place('block', 'block_2', 'tool_flat', self.block_slots[1], stopped_at)
            self.exchange('tool_flat', DOCKS['tool_flat'], returning=True)
            stopped_at = self.feed_object('cylinder_1', self.next_x, 0.14)
            self.detection('cylinder', stopped_at)
            self.exchange('tool_round', DOCKS['tool_round'])
            self.pick_and_place('cylinder', 'cylinder_1', 'tool_round', self.cylinder_slot, stopped_at)
            self.status.publish(Bool(data=True))
            self.get_logger().info(f'Simulation sequence complete. Minimum sampled tray clearance {1000*self.min_gap:.2f} mm')
        except Exception as exc:
            self.get_logger().error('Sequence stopped: ' + str(exc))
            self.status.publish(Bool(data=False))


def main():
    rclpy.init()
    node = PickPlace()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop_event.set()
        node.destroy_node()
        rclpy.try_shutdown()
