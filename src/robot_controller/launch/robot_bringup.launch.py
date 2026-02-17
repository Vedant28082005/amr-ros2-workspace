from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription, TimerAction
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

    # 1. Hardware Node (Handles TB6612FNG Motors + Encoder Odometry + IMU)
    # Starts immediately so the BNO055 can calibrate without vibration.
    hardware_node = Node(
        package='robot_controller',
        executable='hardware_node',
        name='hardware_node',
        output='screen'
    )
    
    # 2. LiDAR Driver (Launches the TG30 communication)
    ydlidar_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(ydlidar_launch_path)
    )

    # 3. Static Transform (Defines physical connection: base_link -> laser_frame)
    static_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=[
            '--x', '0', 
            '--y', '0', 
            '--z', '0.1', 
            '--yaw', '0', 
            '--pitch', '0', 
            '--roll', '0', 
            '--frame-id', 'base_link', 
            '--child-frame-id', 'laser_frame'
        ]
    )

    # DELAY ACTION: Wait 5 seconds before starting the LiDAR and its Transform
    # This prevents the LiDAR motor vibrations from ruining the BNO055 calibration.
    delayed_lidar_and_tf = TimerAction(
        period=5.0,
        actions=[ydlidar_node, static_tf_node]
    )

    return LaunchDescription([
        hardware_node,
        delayed_lidar_and_tf
    ])