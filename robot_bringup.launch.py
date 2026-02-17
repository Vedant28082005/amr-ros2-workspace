from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Path to the YDLidar driver launch file
    ydlidar_launch_path = os.path.join(
        get_package_share_directory('ydlidar_ros2_driver'),
        'launch',
        'ydlidar_launch.py'
    )

    return LaunchDescription([
        # 1. Hardware Node (Handles TB6612FNG Motors + Encoder Odometry)
        Node(
            package='robot_controller',
            executable='hardware_node',
            name='hardware_node',
            output='screen'
        ),
        
        # 2. LiDAR Driver (Launches the TG30 communication)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(ydlidar_launch_path)
        ),

        # 3. Static Transform (Defines where LiDAR is sitting on the robot)
        # Arguments: x y z yaw pitch roll frame_id child_frame_id
        # We place it 10cm (0.1m) high on the center of base_link
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_to_laser',
            arguments=['0', '0', '0.1', '0', '0', '0', 'base_link', 'laser_frame']
        )
    ])
