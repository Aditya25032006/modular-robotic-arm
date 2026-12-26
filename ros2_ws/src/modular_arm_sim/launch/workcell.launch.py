from pathlib import Path
import shlex
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    share = Path(get_package_share_directory('modular_arm_sim'))
    gz_share = Path(get_package_share_directory('ros_gz_sim'))
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    demo = LaunchConfiguration('demo').perform(context).lower() == 'true'
    urdf = (share / 'description/desktop.urdf').read_text().replace(
        '__CONTROLLERS_YAML__', str(share / 'config/controllers.yaml'))
    world = str(share / 'worlds/pharma_cell.sdf')
    egl = LaunchConfiguration('egl').perform(context).lower() == 'true'
    gui_config = share / 'config/gui.config'
    gui_args = '--gui-config ' + shlex.quote(str(gui_config)) + ' ' if gui else ''
    gz_args = '-r ' + ('' if gui else '-s ') + gui_args + ('--headless-rendering ' if egl else '') + shlex.quote(world)
    actions = [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(gz_share / 'launch/gz_sim.launch.py')), launch_arguments={'gz_args': gz_args}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf, 'use_sim_time': True}]),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-name', 'modular_arm', '-topic', 'robot_description', '-allow_renaming', 'false']),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': str(share / 'config/bridge.yaml')}]),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/world/pharma_cell/set_pose@ros_gz_interfaces/srv/SetEntityPose'],
             name='pose_bridge'),
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster', '--controller-manager-timeout', '120']),
        Node(package='controller_manager', executable='spawner',
             arguments=['arm_trajectory_controller', '--controller-manager-timeout', '120']),
        Node(package='modular_arm_sim', executable='package_detector',
             parameters=[{'use_sim_time': True}]),
    ]
    if demo:
        actions.append(Node(package='modular_arm_sim', executable='pick_place',
                            parameters=[str(share / 'config/workcell.yaml'),
                                        {'use_sim_time': True, 'urdf_path': str(share / 'description/desktop.urdf')}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('egl', default_value='false'),
        DeclareLaunchArgument('demo', default_value='true'),
        OpaqueFunction(function=launch_setup)])
