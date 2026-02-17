from launch import LaunchDescription
from launch_ros.actions import LifecycleNode
import os

def generate_launch_description():
    return LaunchDescription([
        LifecycleNode(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            namespace='',
            # Setting 'autostart' to True handles the lifecycle transitions automatically
            parameters=[{
                'use_sim_time': False,
                'base_frame': 'base_link',
                'odom_frame': 'odom',
                'map_frame': 'map',
                'transform_timeout': 2.0,
                'map_update_interval': 1.0, # Forces more frequent map updates
                'resolution': 0.05,
                'minimum_travel_distance': 0.1, # Update map after 10cm movement
                'minimum_travel_heading': 0.1,
                'mode': 'mapping'
            }]
        )
    ])
