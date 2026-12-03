"""Start the real ASAP Delivery Bot."""
import glob
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

import xacro

UART = ['/dev/asap_delivery_arduino', '/dev/serial0', '/dev/ttyAMA0']
USB = ['/dev/ttyUSB0', '/dev/ttyACM0']

def find_device():
    for p in UART + sorted(glob.glob('/dev/serial/by-id/*')) + USB:
        if os.path.exists(p):
            return p
    return None

def setup(context):
    device = LaunchConfiguration('device').perform(context)
    how = 'given'
    if device == 'auto':
        device, how = find_device(), 'auto'
        if device is None:
            raise RuntimeError('device:=auto found no serial port (UART: /dev/serial0; USB: /dev/ttyUSB0). '
                               'Is the Nano connected, and the Pi UART enabled? Or give device:=...')
    xacro_file = os.path.join(FindPackageShare('asap_delivery_description').perform(context), 'urdf', 'asap_delivery.urdf.xacro')
    controllers = PathJoinSubstitution([FindPackageShare('asap_delivery_bringup'), 'config', 'asap_delivery_real_controllers.yaml'])
    robot_description = xacro.process_file(xacro_file, mappings={'hardware': 'real', 'device': device}).toxml()

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
               parameters=[{'robot_description': robot_description}])

    # controller_manager reads the robot description from the /robot_description topic (robot_state_publisher).
    control = Node(package='controller_manager', executable='ros2_control_node', output='screen',
                   parameters=[controllers],
                   remappings=[('~/robot_description', '/robot_description')])

    # --param-file: give each controller its parameters explicitly.
    jsb = Node(package='controller_manager', executable='spawner', output='screen',
               arguments=['joint_state_broadcaster', '--switch-timeout', '30', '--param-file', controllers])
    ddc = Node(package='controller_manager', executable='spawner', output='screen',
               arguments=['diff_drive_controller', '--switch-timeout', '30', '--param-file', controllers,
                          '--controller-ros-args',
                          '-r /diff_drive_controller/cmd_vel:=/cmd_vel -r /diff_drive_controller/odom:=/odom'])
    actions = [LogInfo(msg=f'ASAP Delivery Bot Nano on {device} ({how})'), rsp, control,
               RegisterEventHandler(OnProcessStart(target_action=control, on_start=[jsb, ddc]))]
    return actions + lidar(context, device)

def lidar(context, nano_device):
    """Camsense X1 on USB: /scan in lidar_link. Skipped, with a message, if it can't start."""
    if LaunchConfiguration('lidar').perform(context).lower() not in ('true', '1'):
        return []
    port = LaunchConfiguration('lidar_port').perform(context)
    if port == 'auto':
        # the udev name if the rule is installed, else the first USB serial port that isn't the Nano's
        nano = os.path.realpath(nano_device)
        found = [p for p in ['/dev/asap_delivery_lidar'] + sorted(glob.glob('/dev/ttyUSB*'))
                 if os.path.exists(p) and os.path.realpath(p) != nano]
        if not found:
            return [LogInfo(msg='Lidar: no USB serial port besides the Nano\'s, no /scan. Is the lidar plugged in?')]
        port = found[0]
    if not os.path.exists(port):
        return [LogInfo(msg=f'Lidar: {port} not found, no /scan. Install 99-asap_delivery.rules, or give lidar_port:=...')]
    if os.path.realpath(port) == os.path.realpath(nano_device):
        return [LogInfo(msg=f'Lidar: {port} is the Nano\'s port, no /scan. Give lidar_port:=...')]
    try:
        share = get_package_share_directory('camsense_x1_ros2')
    except PackageNotFoundError:
        return [LogInfo(msg='Lidar: camsense_x1_ros2 is not built in this workspace, no /scan.')]
    return [LogInfo(msg=f'Lidar on {port}'),
            Node(package='camsense_x1_ros2', executable='camsense_x1_node', name='camsense_x1', output='screen',
                 parameters=[os.path.join(share, 'config', 'camsense_x1.yaml'),
                             {'port': port, 'frame_id': 'lidar_link', 'topic': 'scan'}])]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('device', default_value='auto',
                              description='Serial device of the Nano, or auto (Pi UART first, then USB)'),
        DeclareLaunchArgument('lidar', default_value='true', description='Start the Camsense X1 lidar (/scan)'),
        DeclareLaunchArgument('lidar_port', default_value='auto',
                              description='Serial device of the lidar, or auto (/dev/asap_delivery_lidar from the udev rule in '
                                          'config/99-asap_delivery.rules, else the first /dev/ttyUSB* that is not the Nano)'),
        OpaqueFunction(function=setup),
    ])
