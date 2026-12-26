"""Reproduce one upstream MuJoCo run in Gazebo, driven by simulation time."""
from pathlib import Path
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from ros_gz_interfaces.srv import SetEntityPose
from ros_gz_interfaces.msg import Entity
from .kinematics import JOINTS
from .sequence import fill_pose

def main():
    rclpy.init()
    n=rclpy.create_node('swap_replay')
    client=ActionClient(n,FollowJointTrajectory,'/arm_trajectory_controller/follow_joint_trajectory')
    pose=n.create_client(SetEntityPose,'/world/pharma_cell/set_pose')
    frames=np.loadtxt(Path(get_package_share_directory('modular_arm_sim'))/'config/swap.csv',delimiter=',')
    def wait(f):
        rclpy.spin_until_future_complete(n,f,timeout_sec=45)
        if not f.done(): raise TimeoutError('Gazebo replay timed out')
        return f.result()
    try:
        if not client.wait_for_server(timeout_sec=90) or not pose.wait_for_service(timeout_sec=30):
            raise RuntimeError('Trajectory or pose service unavailable')
        while n.get_clock().now().nanoseconds==0:rclpy.spin_once(n,timeout_sec=1)
        goal=FollowJointTrajectory.Goal()
        goal.trajectory.joint_names=list(JOINTS)
        for row in frames:
            goal.trajectory.points.append(JointTrajectoryPoint(positions=row[1:6].tolist(),time_from_start=Duration(seconds=float(row[0])).to_msg()))
        start=n.get_clock().now()+Duration(seconds=2)
        goal.trajectory.header.stamp=start.to_msg()
        action=wait(client.send_goal_async(goal))
        if not action.accepted:raise RuntimeError('Replay rejected')
        end=action.get_result_async()
        i=0
        while i<len(frames):
            t=(n.get_clock().now()-start).nanoseconds*1e-9
            if t<frames[i,0]:
                rclpy.spin_once(n,timeout_sec=.01);continue
            i=max(i,np.searchsorted(frames[:,0],t,side='right')-1)
            row=frames[i]
            req=SetEntityPose.Request()
            req.entity.name='FR1';req.entity.type=Entity.MODEL
            fill_pose(req.pose,row[6:9],row[[10,11,12,9]])
            if not wait(pose.call_async(req)).success:raise RuntimeError('FR1 pose rejected')
            i+=1
        result=wait(end).result
        if result.error_code:raise RuntimeError(result.error_string)
        n.get_logger().info('FR1 replay complete')
    except KeyboardInterrupt:pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
