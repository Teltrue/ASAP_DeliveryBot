"""Simulate ASAP Delivery Bot (asap_delivery) in Gazebo Harmonic, driven through ros2_control like the real..."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

PACKAGE = 'asap_delivery_description'
ROBOT = 'asap_delivery'

def generate_launch_description():
    share = get_package_share_directory(PACKAGE)
    xacro_file = os.path.join(share, 'urdf', ROBOT + '.urdf.xacro')
    controllers = os.path.join(share, 'config', 'controllers.yaml')
    robot_description = ParameterValue(Command(['xacro ', xacro_file, ' hardware:=sim']), value_type=str)

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}])
    gz_launch = PythonLaunchDescriptionSource(
        [PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])])
    gui = LaunchConfiguration('gui')
    gazebo = IncludeLaunchDescription(gz_launch, condition=IfCondition(gui),
                                      launch_arguments={'gz_args': ['-r ', LaunchConfiguration('world')]}.items())
    gazebo_headless = IncludeLaunchDescription(
        gz_launch, condition=UnlessCondition(gui),
        launch_arguments={'gz_args': ['-r -s --headless-rendering ', LaunchConfiguration('world')]}.items())
    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description', '-name', ROBOT, '-z', '0.02'])
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                  parameters=[{'config_file': os.path.join(share, 'config', 'gz_bridge.yaml'), 'use_sim_time': True}])
    # --param-file is needed with --controller-ros-args (which replaces the node arguments).
    jsb = Node(package='controller_manager', executable='spawner', output='screen',
               arguments=['joint_state_broadcaster', '--param-file', controllers])
    ddc = Node(package='controller_manager', executable='spawner', output='screen',
               arguments=['diff_drive_controller', '--param-file', controllers, '--controller-ros-args',
                          '-r /diff_drive_controller/cmd_vel:=/cmd_vel -r /diff_drive_controller/odom:=/odom'])
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(share, 'worlds', 'empty.sdf'),
                              description='Gazebo world (.sdf)'),
        DeclareLaunchArgument('gui', default_value='true', description='false: Gazebo server only, no window'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(share)),
        rsp, gazebo, gazebo_headless, spawn, bridge,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb, ddc])),
    ])
