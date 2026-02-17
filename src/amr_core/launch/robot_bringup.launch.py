from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    ydlidar_launch_path = os.path.join(get_package_share_directory('ydlidar_ros2_driver'), 'launch', 'ydlidar_launch.py')

    serial_bridge_node = Node(package='amr_core', executable='serial_bridge', name='serial_bridge', output='screen')
    ydlidar_node = IncludeLaunchDescription(PythonLaunchDescriptionSource(ydlidar_launch_path))
    
    static_tf_node = Node(
        package='tf2_ros', executable='static_transform_publisher',
        arguments=['--x', '0', '--y', '0', '--z', '0.1', '--yaw', '0', '--pitch', '0', '--roll', '0', '--frame-id', 'base_link', '--child-frame-id', 'laser_frame']
    )

    delayed_lidar_and_tf = TimerAction(period=5.0, actions=[ydlidar_node, static_tf_node])

    return LaunchDescription([serial_bridge_node, delayed_lidar_and_tf])
